// Physics validation tests: every module must reproduce known analytic
// results before it is allowed to "feel" right. No external deps.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

#include "drive/RigidBody.h"
#include "drive/Simulation.h"
#include "drive/Vehicle.h"

using namespace drive;

namespace {

struct TestCase { const char* name; std::function<void()> fn; };
std::vector<TestCase>& registry() { static std::vector<TestCase> r; return r; }
int g_failures = 0;
bool g_currentFailed = false;

struct Registrar { Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); } };

#define TEST(name) \
    static void name(); \
    static Registrar reg_##name(#name, name); \
    static void name()

#define EXPECT_NEAR(actual, expected, tol)                                                   \
    do {                                                                                     \
        const double a_ = (actual), e_ = (expected), t_ = (tol);                             \
        if (!(std::abs(a_ - e_) <= t_)) {                                                    \
            std::printf("    FAIL %s:%d  %s = %.9g, expected %.9g (tol %.3g)\n", __FILE__,   \
                        __LINE__, #actual, a_, e_, t_);                                      \
            g_currentFailed = true;                                                          \
        }                                                                                    \
    } while (0)

#define EXPECT_TRUE(cond)                                                                    \
    do {                                                                                     \
        if (!(cond)) {                                                                       \
            std::printf("    FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                  \
            g_currentFailed = true;                                                          \
        }                                                                                    \
    } while (0)

constexpr double kDt = 1.0 / 1000.0; // 1 kHz physics
constexpr double kG = 9.81;
constexpr double kPi = std::numbers::pi;

} // namespace

// ---------------------------------------------------------------- math
TEST(quaternion_rotates_vector) {
    const Quat q = Quat::fromAxisAngle({0, 1, 0}, kPi / 2); // yaw 90° left
    const Vec3 v = q.rotate({1, 0, 0});
    EXPECT_NEAR(v.x, 0.0, 1e-12);
    EXPECT_NEAR(v.z, -1.0, 1e-12); // forward rotates to the left (-Z)
    const Vec3 back = q.inverseRotate(v);
    EXPECT_NEAR(back.x, 1.0, 1e-12);
}

// ---------------------------------------------------------------- rigid body
TEST(free_fall_matches_analytic) {
    RigidBody b(1000.0, {1, 1, 1});
    for (int i = 0; i < 1000; ++i) { b.applyForce({0, -kG * b.mass(), 0}); b.integrate(kDt); }
    EXPECT_NEAR(b.linearVelocity.y, -kG, 1e-9);
    // Symplectic Euler is O(dt): error ~ 0.5*g*dt*t = 4.9 mm after 1 s.
    EXPECT_NEAR(b.position.y, -0.5 * kG, 6e-3);
}

TEST(constant_spin_integrates_orientation) {
    RigidBody b(1.0, {1, 1, 1});
    b.angularVelocity = {0, kPi / 2, 0}; // 90°/s yaw
    for (int i = 0; i < 1000; ++i) b.integrate(kDt);
    const Vec3 fwd = b.toWorldDir({1, 0, 0});
    EXPECT_NEAR(fwd.x, 0.0, 2e-3);
    EXPECT_NEAR(fwd.z, -1.0, 2e-3);
}

TEST(torque_free_tumble_conserves_momentum_and_energy) {
    // Asymmetric body spinning about a non-principal axis: precesses, but L and E are invariants.
    RigidBody b(1400.0, boxInertia(1400.0, 4.5, 1.4, 1.8));
    b.angularVelocity = {0.3, 2.0, 0.5};
    const Vec3 L0 = b.angularMomentum();
    const double E0 = b.kineticEnergy();
    for (int i = 0; i < 2000; ++i) b.integrate(kDt);
    const Vec3 L1 = b.angularMomentum();
    EXPECT_NEAR((L1 - L0).length() / L0.length(), 0.0, 0.01);
    EXPECT_NEAR(b.kineticEnergy() / E0, 1.0, 0.01);
}

TEST(off_centre_force_creates_torque) {
    RigidBody b(1.0, {1, 1, 1});
    b.applyForceAtPoint({0, 1, 0}, {1, 0, 0}); // push up at +X -> pitch about +Z
    EXPECT_NEAR(b.accumulatedTorque().z, 1.0, 1e-12);
}

// ---------------------------------------------------------------- fixed step
TEST(fixed_timestep_is_frame_rate_independent) {
    int calls = 0;
    Simulation sim(1000.0, [&](double) { ++calls; });
    for (int f = 0; f < 60; ++f) sim.advance(1.0 / 60.0);
    EXPECT_TRUE(calls == 1000);

    int calls2 = 0;
    Simulation sim2(1000.0, [&](double) { ++calls2; });
    for (int f = 0; f < 144; ++f) sim2.advance(1.0 / 144.0);
    EXPECT_TRUE(calls2 == 1000);
}

// ---------------------------------------------------------------- suspension
static Vehicle settledCar(double seconds) {
    Vehicle car;
    FlatGround ground;
    car.reset({0, car.touchdownHeight(), 0});
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 0; i < n; ++i) car.step(kDt, ground);
    return car;
}

TEST(static_sag_matches_hookes_law) {
    const Vehicle car = settledCar(10.0);
    const double k = car.wheels[0].suspension.params.springRate;
    const double expected = car.body.mass() * kG / (4.0 * k);
    for (const auto& w : car.wheels) {
        EXPECT_TRUE(w.suspension.state.contact);
        EXPECT_NEAR(w.suspension.state.compression, expected, expected * 0.01);
        EXPECT_NEAR(w.suspension.state.force, car.body.mass() * kG / 4.0, 5.0);
    }
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 1e-4);
}

TEST(wheel_loads_sum_to_weight) {
    const Vehicle car = settledCar(10.0);
    double total = 0.0;
    for (const auto& w : car.wheels) total += w.suspension.state.force;
    EXPECT_NEAR(total, car.body.mass() * kG, 1.0);
}

TEST(heave_frequency_matches_spring_mass) {
    // Undamped heave: f = (1/2pi) * sqrt(4k / m).
    VehicleParams p;
    p.front.damperBump = p.front.damperRebound = 0.0;
    p.rear.damperBump = p.rear.damperRebound = 0.0;
    Vehicle car(p);
    FlatGround ground;
    // Start slightly compressed so the undamped bounce never lifts a wheel.
    car.reset({0, car.touchdownHeight() - 0.02, 0});
    for (int i = 0; i < 3000; ++i) car.step(kDt, ground);

    // Count upward zero-crossings of vertical velocity over 10 s.
    int crossings = 0;
    double firstT = -1, lastT = -1, prevVy = car.body.linearVelocity.y;
    for (int i = 0; i < 10000; ++i) {
        car.step(kDt, ground);
        const double vy = car.body.linearVelocity.y;
        if (prevVy < 0.0 && vy >= 0.0) {
            const double t = i * kDt;
            if (firstT < 0) firstT = t;
            lastT = t;
            ++crossings;
        }
        prevVy = vy;
    }
    EXPECT_TRUE(crossings > 5);
    const double measured = (crossings - 1) / (lastT - firstT);
    const double k = p.front.springRate;
    const double expected = std::sqrt(4.0 * k / p.mass) / (2.0 * kPi);
    EXPECT_NEAR(measured, expected, expected * 0.02);
}

// ---------------------------------------------------------------- tire model
TEST(magic_curve_peaks_at_one_and_is_odd) {
    const TireModel tire;
    for (const MagicCurve* c : {&tire.curveLong(), &tire.curveLat()}) {
        EXPECT_NEAR(c->eval(1.0), 1.0, 1e-9);
        EXPECT_TRUE(c->eval(0.98) < 1.0 && c->eval(1.02) < 1.0);
        EXPECT_NEAR(c->eval(-0.7), -c->eval(0.7), 1e-12);
        const double h = 1e-6;
        EXPECT_NEAR(c->eval(h) / h, c->slopeAtZero(), 1e-4);
    }
}

TEST(tire_pure_slip_peaks_at_mu_times_load) {
    const TireModel tire;
    const TireParams& p = tire.params();
    const double Fz = p.nominalLoad; // load factor exactly 1
    EXPECT_NEAR(tire.forces(p.peakSlipRatio, 0.0, Fz).Fx, p.muLong * Fz, 1e-6);
    EXPECT_NEAR(tire.forces(-p.peakSlipRatio, 0.0, Fz).Fx, -p.muLong * Fz, 1e-6);
    EXPECT_NEAR(tire.forces(0.0, std::tan(p.peakSlipAngle), Fz).Fy, p.muLat * Fz, 1e-6);
    // Locked wheel (slip -1): sliding grip well below peak, as on a real tire.
    const double locked = -tire.forces(-1.0, 0.0, Fz).Fx / (p.muLong * Fz);
    EXPECT_TRUE(locked > 0.70 && locked < 0.85);
}

TEST(tire_never_exceeds_friction_ellipse) {
    const TireModel tire;
    const TireParams& p = tire.params();
    const double Fz = p.nominalLoad;
    double worst = 0.0;
    for (int i = -40; i <= 40; ++i)
        for (int j = -40; j <= 40; ++j) {
            const double kappa = i * 0.025;           // -100 % .. +100 %
            const double tanA = std::tan(j * 0.0175); // -40 .. +40 degrees
            const TireForce f = tire.forces(kappa, tanA, Fz);
            const double e = std::hypot(f.Fx / (p.muLong * Fz), f.Fy / (p.muLat * Fz));
            worst = std::max(worst, e);
            // Force always points with the slip (never pulls the wrong way).
            EXPECT_TRUE(f.Fx * kappa >= 0.0 && f.Fy * tanA >= 0.0);
        }
    EXPECT_TRUE(worst <= 1.0 + 1e-9);
    // Combined slip costs grip: full braking at full cornering gives less of each.
    const TireForce both = tire.forces(p.peakSlipRatio, std::tan(p.peakSlipAngle), Fz);
    EXPECT_TRUE(both.Fx < 0.8 * p.muLong * Fz && both.Fy < 0.8 * p.muLat * Fz);
}

TEST(tire_load_sensitivity_is_sublinear) {
    const TireModel tire;
    const TireParams& p = tire.params();
    const double f1 = tire.forces(0.0, std::tan(p.peakSlipAngle), p.nominalLoad).Fy;
    const double f2 = tire.forces(0.0, std::tan(p.peakSlipAngle), 2.0 * p.nominalLoad).Fy;
    EXPECT_NEAR(f2 / f1, 2.0 * (1.0 - p.loadSensitivity), 1e-9); // = 1.8 with defaults
}

// ---------------------------------------------------------------- driving
static VehicleParams noAero() {
    VehicleParams p;
    p.dragArea = 0.0;
    return p;
}

static void settle(Vehicle& car, const Ground& ground, double seconds) {
    car.reset({0, car.touchdownHeight(), 0});
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) car.step(kDt, ground);
}

static void launchAt(Vehicle& car, double speed) {
    car.body.linearVelocity = car.body.toWorldDir({speed, 0, 0});
    for (auto& w : car.wheels) w.state.omega = speed / w.radius();
}

TEST(parked_car_stays_perfectly_still) {
    Vehicle car;
    FlatGround ground;
    settle(car, ground, 5.0);
    const Vec3 p0 = car.body.position;
    double maxV = 0.0, maxW = 0.0;
    for (int i = 0; i < 5000; ++i) {
        car.step(kDt, ground);
        maxV = std::max(maxV, car.body.linearVelocity.length());
        for (const auto& w : car.wheels) maxW = std::max(maxW, std::abs(w.state.omega));
    }
    EXPECT_NEAR(maxV, 0.0, 1e-4);
    EXPECT_NEAR(maxW, 0.0, 1e-3);
    EXPECT_NEAR((car.body.position - p0).length(), 0.0, 1e-4); // < 0.1 mm creep in 5 s
}

TEST(coasting_matches_rolling_resistance) {
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 5.0);
    launchAt(car, 20.0);
    for (int i = 0; i < 1000; ++i) car.step(kDt, ground); // let slip settle
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 5000; ++i) car.step(kDt, ground);
    const double v1 = car.forwardSpeed();

    // Rolling resistance acts on the wheels; the spinning wheels' inertia adds
    // effective mass: a = Crr*m*g / (m + 4*I/R^2)
    const double R = car.wheels[0].radius();
    const double Crr = p.wheel.tire.rollingResistance;
    const double a = Crr * p.mass * kG / (p.mass + 4.0 * p.wheel.spinInertia / (R * R));
    EXPECT_NEAR(v0 - v1, a * 5.0, 0.01);
    // and it rolls dead straight
    EXPECT_NEAR(car.body.position.z, 0.0, 1e-3);
}

TEST(acceleration_matches_newtons_law) {
    VehicleParams p = noAero();
    p.maxWheelTorque = 1000.0; // well below the traction limit
    p.maxPower = 1e9;          // so torque stays constant
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 5.0);
    car.inputs.throttle = 1.0;
    for (int i = 0; i < 1000; ++i) car.step(kDt, ground); // past the initial transient
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    const double v1 = car.forwardSpeed();

    // m*a = T/R - Crr*m*g - (wheel spin-up), so a = (T/R - Crr*m*g) / (m + 4*I/R^2)
    const double R = car.wheels[0].radius();
    const double expected = (p.maxWheelTorque / R - p.wheel.tire.rollingResistance * p.mass * kG) /
                            (p.mass + 4.0 * p.wheel.spinInertia / (R * R));
    EXPECT_NEAR((v1 - v0) / 2.0, expected, expected * 0.02);
}

TEST(locked_wheel_braking_uses_sliding_grip_then_stays_stopped) {
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 5.0);
    launchAt(car, 20.0);
    car.inputs.brake = 1.0;
    int steps = 0;
    bool allLocked = true;
    while (car.forwardSpeed() > 2.0 && steps < 20000) {
        car.step(kDt, ground);
        if (steps > 300)
            for (const auto& w : car.wheels) allLocked = allLocked && w.state.locked;
        ++steps;
    }
    const double decelG = (20.0 - car.forwardSpeed()) / (steps * kDt) / kG;
    EXPECT_TRUE(allLocked);
    // Sliding grip ~0.79 x mu(1.05) ~ 0.83 g, a bit less from load sensitivity under weight transfer.
    EXPECT_TRUE(decelG > 0.70 && decelG < 0.86);

    for (int i = 0; i < 3000; ++i) car.step(kDt, ground);
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 1e-3);
}

TEST(low_speed_turn_matches_ackermann_radius) {
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    const double steerAngle = 0.1; // rad at the centre of the front axle
    car.inputs.steer = steerAngle / p.maxSteerAngle;
    const double target = 5.0;
    for (int i = 0; i < 15000; ++i) {
        car.inputs.throttle = std::clamp(0.5 * (target - car.forwardSpeed()), 0.0, 1.0);
        car.step(kDt, ground);
    }
    const double yawRate = car.body.angularVelocity.y; // + = turning left
    const double measuredR = car.forwardSpeed() / yawRate;
    const double expectedR = p.wheelbase / std::tan(steerAngle);
    EXPECT_TRUE(yawRate > 0.0);
    EXPECT_NEAR(measuredR, expectedR, expectedR * 0.05);
}

// Sharp turn at 60 km/h. Rollover threshold = g * (track/2) / h_cog.
// Sedan (h ~0.51 m): threshold ~1.5 g > tire grip ~1 g -> slides, stays upright.
// Top-heavy (h ~0.86 m): threshold ~0.9 g < tire grip -> tips over.
struct TurnResult { double minUpY; double maxLatG; };
static TurnResult sharpTurn(double mountHeight) {
    VehicleParams p = noAero();
    p.mountHeight = mountHeight;
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    launchAt(car, 16.7);
    TurnResult r{1.0, 0.0};
    Vec3 prevV = car.body.linearVelocity;
    for (int i = 0; i < 3000; ++i) {
        car.inputs.steer = std::min(1.0, i * kDt / 0.3) * (0.12 / p.maxSteerAngle); // 0.3 s ramp
        car.step(kDt, ground);
        const Vec3 a = (car.body.linearVelocity - prevV) / kDt;
        prevV = car.body.linearVelocity;
        const Vec3 right = car.body.toWorldDir({0, 0, 1});
        r.maxLatG = std::max(r.maxLatG, std::abs(dot(a, right)) / kG);
        r.minUpY = std::min(r.minUpY, car.body.toWorldDir({0, 1, 0}).y);
    }
    return r;
}

TEST(sedan_slides_but_top_heavy_vehicle_rolls_over) {
    const TurnResult sedan = sharpTurn(0.05);
    EXPECT_TRUE(sedan.minUpY > 0.95); // never tilts more than ~18 degrees
    EXPECT_TRUE(sedan.maxLatG > 0.85 && sedan.maxLatG < 1.15); // used the tires' full grip
    const TurnResult tall = sharpTurn(-0.30);
    EXPECT_TRUE(tall.minUpY < 0.3); // tipped over
}

// ----------------------------------------------------------------
int main() {
    std::printf("drivecore physics tests\n");
    for (const auto& t : registry()) {
        g_currentFailed = false;
        t.fn();
        std::printf("  [%s] %s\n", g_currentFailed ? "FAIL" : " OK ", t.name);
        if (g_currentFailed) ++g_failures;
    }
    std::printf("%zu tests, %d failed\n", registry().size(), g_failures);
    return g_failures == 0 ? 0 : 1;
}
