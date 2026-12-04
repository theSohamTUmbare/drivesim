// Physics validation tests: every module must reproduce known analytic
// results before it is allowed to "feel" right. No external deps.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "drive/RigidBody.h"
#include "drive/Simulation.h"
#include "drive/Vehicle.h"
#include "drive/load/CarLoader.h"
#include "drive/proving/Proving.h"
#include "drive/Heightfield.h"
#include "drive/world/RoadDriver.h"
#include "drive/world/RoadWorld.h"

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

// Settled equilibrium of the reference car: per-corner road load, spring force, travel.
struct Corner { double load, spring, compression, tireDeflection; };
static Corner cornerEquilibrium(const Vehicle& car) {
    const auto& w = car.wheels[0];
    Corner c{};
    c.load = car.body.mass() * kG / 4.0;
    c.spring = c.load - w.unsprungMass() * kG; // the spring carries the body, not the wheel
    c.compression = c.spring / w.suspension.params.springRate;
    c.tireDeflection = c.load / w.params.tire.verticalStiffness;
    return c;
}

TEST(static_sag_and_tire_squash_match_hookes_law) {
    const Vehicle car = settledCar(10.0);
    const Corner e = cornerEquilibrium(car);
    for (const auto& w : car.wheels) {
        EXPECT_TRUE(w.suspension.state.contact);
        // Negative camber makes the tires push inward; the linkage turns that into a
        // small lift (jacking), which the spring doesn't have to carry.
        const double springShare = (e.spring - w.suspension.state.linkForce) / w.suspension.params.springRate;
        EXPECT_NEAR(w.suspension.state.compression, springShare, e.compression * 0.005);
        EXPECT_NEAR(w.suspension.state.compression, w.suspension.params.rideCompression, e.compression * 0.02);
        EXPECT_NEAR(w.suspension.state.tireDeflection, e.tireDeflection, e.tireDeflection * 0.01);
        EXPECT_NEAR(w.suspension.state.normalLoad, e.load, 5.0);
    }
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 1e-4);
}

TEST(wheel_loads_sum_to_weight) {
    const Vehicle car = settledCar(10.0);
    double total = 0.0;
    for (const auto& w : car.wheels) total += w.suspension.state.normalLoad;
    EXPECT_NEAR(total, car.body.mass() * kG, 1.0);
}

// Quarter car: body share m_s on spring k, wheel m_u on tire kt. Its two
// natural frequencies solve  m_s m_u w^4 - (m_s (k + kt) + m_u k) w^2 + k kt = 0.
static std::pair<double, double> quarterCarHz(double ms, double mu, double k, double kt) {
    const double a = ms * mu, b = -(ms * (k + kt) + mu * k), c = k * kt;
    const double disc = std::sqrt(b * b - 4.0 * a * c);
    return {std::sqrt((-b - disc) / (2.0 * a)) / (2.0 * kPi), std::sqrt((-b + disc) / (2.0 * a)) / (2.0 * kPi)};
}

// Frequency of a signal from its upward crossings of its own mean.
static double measureHz(const std::vector<double>& x, double dt) {
    double mean = 0.0;
    for (double v : x) mean += v;
    mean /= static_cast<double>(x.size());
    int crossings = 0;
    double first = -1.0, last = -1.0;
    for (size_t i = 1; i < x.size(); ++i)
        if (x[i - 1] < mean && x[i] >= mean) {
            const double t = static_cast<double>(i) * dt;
            if (first < 0.0) first = t;
            last = t;
            ++crossings;
        }
    return crossings > 1 ? (crossings - 1) / (last - first) : 0.0;
}

static VehicleParams undamped() {
    VehicleParams p;
    for (SuspensionParams* s : {&p.front, &p.rear}) s->damperBump = s->damperRebound = 0.0;
    p.wheelFront.tire.verticalDamping = p.wheelRear.tire.verticalDamping = 0.0;
    return p;
}

TEST(body_bounce_matches_quarter_car_model) {
    const VehicleParams p = undamped();
    Vehicle car(p);
    FlatGround ground;
    // Start at equilibrium, body pushed 2 cm down: mostly the slow body mode.
    const Corner e = cornerEquilibrium(car);
    car.reset({0, car.touchdownHeight() - e.compression - e.tireDeflection - 0.02, 0});
    for (auto& w : car.wheels) w.suspension.state.extension = w.suspension.params.restLength - e.compression - 0.02;
    std::vector<double> y;
    for (int i = 0; i < 10000; ++i) {
        car.step(kDt, ground);
        y.push_back(car.body.position.y);
    }
    const double mu = car.wheels[0].unsprungMass();
    const double expected = quarterCarHz(p.mass / 4.0 - mu, mu, p.front.springRate,
                                         p.wheelFront.tire.verticalStiffness).first; // ~1.6 Hz
    EXPECT_NEAR(measureHz(y, kDt), expected, expected * 0.02);
}

TEST(wheel_hop_matches_quarter_car_model) {
    // Like a real wheel-hop rig: the body is bolted in place, the wheel bounces
    // between its spring and the tire: f = sqrt((k + kt) / m_u) / 2pi.
    const VehicleParams p = undamped();
    Vehicle car(p);
    FlatGround ground;
    const Vec3 noGravity{0, 0, 0};
    const double k = p.front.springRate, kt = p.wheelFront.tire.verticalStiffness;
    // Body 5 cm below touchdown, shared by spring and tire (tire squashed ~6.7 mm),
    // then the wheel nudged 2 mm: the tire never leaves the road.
    const double squeeze = 0.05;
    const double comp = squeeze * kt / (k + kt);
    car.reset({0, car.touchdownHeight() - squeeze, 0});
    for (auto& w : car.wheels) w.suspension.state.extension = w.suspension.params.restLength - comp + 0.002;
    const Vec3 pinned = car.body.position;
    std::vector<double> x;
    for (int i = 0; i < 1000; ++i) {
        car.step(kDt, ground, noGravity);
        car.body.position = pinned;
        car.body.orientation = {};
        car.body.linearVelocity = car.body.angularVelocity = {};
        x.push_back(car.wheels[0].suspension.state.extension);
    }
    const double mu = car.wheels[0].unsprungMass();
    const double expected = std::sqrt((k + kt) / mu) / (2.0 * kPi); // ~11.8 Hz
    EXPECT_NEAR(measureHz(x, kDt), expected, expected * 0.02);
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

// Rolling at `speed` in neutral (engine idling, decoupled).
static void launchAt(Vehicle& car, double speed) {
    car.body.linearVelocity = car.body.toWorldDir({speed, 0, 0});
    for (auto& w : car.wheels) w.state.omega = speed / w.radius();
    car.drivetrain.state.automatic = false;
    car.drivetrain.state.gear = 0;
}

// Rolling at `speed` in `gear` with the clutch locked and the engine matched.
static void cruiseInGear(Vehicle& car, double speed, int gear) {
    launchAt(car, speed);
    auto& d = car.drivetrain;
    d.state.gear = gear;
    d.state.clutchLocked = true;
    d.state.clutchEngagement = 1.0;
    d.state.engineOmega = speed / car.wheels[d.drivenLeft()].radius() * d.totalRatio();
}

// Flat torque, no engine braking, one gear: makes the expected answers exact.
static VehicleParams flatTorqueCar(double torque, double motoring, double totalRatio) {
    VehicleParams p = noAero();
    p.drivetrain.engine.torqueCurve = Curve::constant(torque);
    p.drivetrain.engine.motoringCurve = Curve::constant(motoring);
    p.drivetrain.engine.redlineRpm = 20000;
    p.drivetrain.gearbox.ratios = {1.0};
    p.drivetrain.differential.finalDrive = totalRatio;
    p.drivetrain.gearbox.efficiency = p.drivetrain.differential.efficiency = 1.0; // lossless unless a test says so
    return p;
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
    const double Crr = p.wheelFront.tire.rollingResistance;
    const double a = Crr * p.mass * kG / (p.mass + 4.0 * p.wheelFront.spinInertia / (R * R));
    EXPECT_NEAR(v0 - v1, a * 5.0, 0.01);
    // and it rolls dead straight
    EXPECT_NEAR(car.body.position.z, 0.0, 1e-3);
}

// Effective mass of the car with its wheels and engine spinning up too.
static double effectiveMass(const VehicleParams& p, double R, double G) {
    return p.mass + 4.0 * p.wheelFront.spinInertia / (R * R) + p.drivetrain.engine.inertia * G * G / (R * R);
}

TEST(acceleration_matches_newtons_law_through_the_gears) {
    const double T = 150.0, G = 3.0;
    const VehicleParams p = flatTorqueCar(T, 0.0, G);
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    cruiseInGear(car, 15.0, 1);
    car.inputs.throttle = 1.0;
    for (int i = 0; i < 1000; ++i) car.step(kDt, ground);
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    const double v1 = car.forwardSpeed();

    // a = (T*G/R - Crr*m*g) / (m + 4*Iw/R^2 + Ie*G^2/R^2)
    const double R = car.wheels[0].radius();
    const double expected =
        (T * G / R - p.wheelFront.tire.rollingResistance * p.mass * kG) / effectiveMass(p, R, G);
    EXPECT_NEAR((v1 - v0) / 2.0, expected, expected * 0.02);
    // The clutch held, and the engine turns exactly G times the driven wheels.
    const auto& d = car.drivetrain;
    EXPECT_TRUE(d.state.clutchLocked);
    const double carrier = 0.5 * (car.wheels[RL].state.omega + car.wheels[RR].state.omega);
    EXPECT_NEAR(d.state.engineOmega / (G * carrier), 1.0, 1e-3);
}

TEST(drivetrain_losses_take_their_share_of_the_torque) {
    const double T = 150.0, G = 3.0;
    VehicleParams p = flatTorqueCar(T, 0.0, G);
    p.drivetrain.gearbox.efficiency = 0.95;
    p.drivetrain.differential.efficiency = 0.95;
    const double eta = 0.95 * 0.95;
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    cruiseInGear(car, 15.0, 1);
    car.inputs.throttle = 1.0;
    for (int i = 0; i < 1000; ++i) car.step(kDt, ground);
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    const double v1 = car.forwardSpeed();
    // a = (eta*T*G/R - Crr*m*g) / (m + 4*Iw/R^2 + Ie*G^2/R^2)
    const double R = car.wheels[0].radius();
    const double expected =
        (eta * T * G / R - p.wheelFront.tire.rollingResistance * p.mass * kG) / effectiveMass(p, R, G);
    EXPECT_NEAR((v1 - v0) / 2.0, expected, expected * 0.02);
}

TEST(engine_braking_matches_motoring_torque) {
    const double Tm = -40.0, G = 3.0;
    const VehicleParams p = flatTorqueCar(150.0, Tm, G);
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    cruiseInGear(car, 20.0, 1);
    for (int i = 0; i < 500; ++i) car.step(kDt, ground);
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    const double v1 = car.forwardSpeed();

    const double R = car.wheels[0].radius();
    const double expected =
        (-Tm * G / R + p.wheelFront.tire.rollingResistance * p.mass * kG) / effectiveMass(p, R, G);
    EXPECT_NEAR((v0 - v1) / 2.0, expected, expected * 0.02);
}

TEST(first_gear_top_speed_is_set_by_the_rev_limiter) {
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    car.drivetrain.state.automatic = false;
    car.drivetrain.state.gear = 1;
    car.inputs.throttle = 1.0;
    double maxRpm = 0.0;
    for (int i = 0; i < 15000; ++i) {
        car.step(kDt, ground);
        maxRpm = std::max(maxRpm, car.drivetrain.rpm());
    }
    const auto& dp = p.drivetrain;
    const double G = dp.gearbox.ratios[0] * dp.differential.finalDrive;
    const double expected = dp.engine.redlineRpm * 2.0 * kPi / 60.0 / G * car.wheels[RL].radius(); // ~17.4 m/s
    EXPECT_NEAR(car.forwardSpeed(), expected, expected * 0.03);
    EXPECT_TRUE(maxRpm < dp.engine.redlineRpm + 200.0);
}

TEST(automatic_gearbox_drives_through_the_gears) {
    Vehicle car; // with aero drag
    FlatGround ground;
    settle(car, ground, 3.0);
    car.inputs.throttle = 1.0;
    double maxRpm = 0.0, minRpm = 1e9, t100 = -1.0;
    for (int i = 0; i < 30000; ++i) {
        car.step(kDt, ground);
        maxRpm = std::max(maxRpm, car.drivetrain.rpm());
        minRpm = std::min(minRpm, car.drivetrain.rpm());
        if (t100 < 0.0 && car.forwardSpeed() >= 100.0 / 3.6) t100 = i * kDt;
    }
    const auto& dp = car.params().drivetrain;
    EXPECT_TRUE(car.drivetrain.state.gear >= 4);
    EXPECT_TRUE(maxRpm < dp.engine.redlineRpm);        // shifts before the limiter
    EXPECT_TRUE(minRpm > dp.engine.idleRpm - 150.0);   // never bogs down or stalls
    // Sanity window for a 152 hp, 1400 kg RWD sedan (real cars: ~8.5-10 s).
    EXPECT_TRUE(t100 > 6.0 && t100 < 12.0);
    std::printf("    (0-100 km/h: %.2f s, gear %d after 30 s at %.0f km/h)\n", t100, car.drivetrain.state.gear,
                car.forwardSpeed() * 3.6);
}

// Wheel speed ratio across the driven axle in a steady low-speed left turn.
static double rearSpeedRatioInTurn(DiffType diff, double steerAngle) {
    VehicleParams p = noAero();
    p.drivetrain.differential.type = diff;
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    car.inputs.steer = steerAngle / p.maxSteerAngle;
    for (int i = 0; i < 15000; ++i) {
        car.inputs.throttle = std::clamp(0.5 * (5.0 - car.forwardSpeed()), 0.0, 1.0);
        car.step(kDt, ground);
    }
    return car.wheels[RR].state.omega / car.wheels[RL].state.omega; // outer / inner
}

TEST(open_diff_lets_wheels_differ_locked_diff_does_not) {
    const VehicleParams p;
    const double steer = 0.1;
    const double R = p.wheelbase / std::tan(steer); // turn radius at the rear axle
    const double geometric = (R + 0.5 * p.trackRear) / (R - 0.5 * p.trackRear);
    EXPECT_NEAR(rearSpeedRatioInTurn(DiffType::Open, steer), geometric, (geometric - 1.0) * 0.05);
    EXPECT_NEAR(rearSpeedRatioInTurn(DiffType::Locked, steer), 1.0, 1e-4);
}

// ---------------------------------------------------------------- part files
static const std::filesystem::path kData = DRIVE_DATA_DIR;

static std::string readText(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

static std::string replaceOnce(std::string s, const std::string& from, const std::string& to) {
    const auto pos = s.find(from);
    if (pos != std::string::npos) s.replace(pos, from.size(), to);
    return s;
}

static std::string loadError(const std::string& json) {
    try {
        load::loadCarFromString(json, kData / "parts", "test.json");
    } catch (const load::LoadError& e) {
        return e.what();
    }
    return "";
}

TEST(reference_car_file_matches_the_reference_car) {
    const VehicleParams f = load::loadCar(kData / "cars" / "sedan_rwd.json", kData / "parts");
    const VehicleParams d; // C++ defaults: the car every physics test above uses
    EXPECT_NEAR(f.mass, d.mass, 1e-9);
    EXPECT_NEAR(f.wheelbase, d.wheelbase, 1e-9);
    EXPECT_NEAR(f.mountHeight, d.mountHeight, 1e-9);
    EXPECT_NEAR(f.maxSteerAngle, d.maxSteerAngle, 1e-3);
    EXPECT_NEAR(f.rear.springRate, d.rear.springRate, 1e-9);
    EXPECT_NEAR(f.rear.wheelRadius, d.rear.wheelRadius, 1e-9);
    EXPECT_NEAR(f.wheelRear.tire.muLat, d.wheelRear.tire.muLat, 1e-9);
    EXPECT_NEAR(f.wheelRear.tire.peakSlipAngle, d.wheelRear.tire.peakSlipAngle, 1e-3);
    EXPECT_NEAR(f.brakeTorqueFront, d.brakeTorqueFront, 1e-9);
    EXPECT_NEAR(f.front.antiRollBarRate, d.front.antiRollBarRate, 1e-9);
    EXPECT_NEAR(f.rear.rollCenterHeight, d.rear.rollCenterHeight, 1e-9);
    EXPECT_NEAR(f.rear.staticCamber, d.rear.staticCamber, 1e-9);
    EXPECT_NEAR(f.front.camberGain, d.front.camberGain, 1e-9);
    EXPECT_NEAR(f.front.unsprungMass, d.front.unsprungMass, 1e-9);
    EXPECT_NEAR(f.wheelRear.mass, d.wheelRear.mass, 1e-9);
    EXPECT_NEAR(f.wheelRear.tire.verticalStiffness, d.wheelRear.tire.verticalStiffness, 1e-9);
    EXPECT_NEAR(f.wheelRear.tire.pneumaticTrail, d.wheelRear.tire.pneumaticTrail, 1e-9);
    EXPECT_TRUE(f.drivetrain.gearbox.ratios == d.drivetrain.gearbox.ratios);
    EXPECT_NEAR(f.drivetrain.differential.finalDrive, d.drivetrain.differential.finalDrive, 1e-9);
    for (double rpm : {900.0, 2500.0, 4000.0, 6500.0})
        EXPECT_NEAR(f.drivetrain.engine.torqueCurve(rpm), d.drivetrain.engine.torqueCurve(rpm), 1e-9);
}

TEST(part_overrides_change_only_what_they_name) {
    const VehicleParams s = load::loadCar(kData / "cars" / "sedan_rwd_sport.json", kData / "parts");
    const VehicleParams d;
    EXPECT_NEAR(s.rear.springRate, 36000.0, 1e-9);
    EXPECT_NEAR(s.rear.damperRebound, 2900.0, 1e-9);
    EXPECT_NEAR(s.rear.damperBump, d.rear.damperBump, 1e-9); // inherited from the base part
    EXPECT_NEAR(s.wheelRear.tire.muLat, 1.10, 1e-9);
    EXPECT_NEAR(s.wheelRear.tire.peakSlipAngle, 8.0 * kPi / 180.0, 1e-9);
    EXPECT_NEAR(s.wheelRear.tire.relaxLengthLat, d.wheelRear.tire.relaxLengthLat, 1e-9);
    EXPECT_TRUE(s.drivetrain.differential.type == DiffType::ClutchLsd);
}

TEST(part_file_mistakes_are_reported_clearly) {
    const std::string car = readText(kData / "cars" / "sedan_rwd.json");
    EXPECT_TRUE(!car.empty());
    EXPECT_TRUE(loadError(car).empty()); // the untouched file loads

    const std::string typo = loadError(replaceOnce(car, "\"drag_area_m2\"", "\"drag_aera_m2\""));
    EXPECT_TRUE(typo.find("drag_area_m2") != std::string::npos); // missing the real field

    const std::string extra = loadError(replaceOnce(car, "\"mass_kg\": 1400,", "\"mass_kg\": 1400, \"colour\": \"red\","));
    EXPECT_TRUE(extra.find("colour") != std::string::npos && extra.find("unknown field") != std::string::npos);

    const std::string range = loadError(replaceOnce(
        car, "\"tires_rear\": \"tires/touring_road\"", "\"tires_rear\": {\"base\": \"tires/touring_road\", \"mu_lat\": 30}"));
    EXPECT_TRUE(range.find("mu_lat") != std::string::npos && range.find("got 30") != std::string::npos);
    std::printf("    (example error: %s)\n", range.c_str());

    const std::string missing = loadError(replaceOnce(car, "engines/i4_2l_na", "engines/v12_imaginary"));
    EXPECT_TRUE(missing.find("not found") != std::string::npos);

    const std::string wrongKind = loadError(replaceOnce(car, "\"clutch\": \"clutches/single_plate_350\"",
                                                        "\"clutch\": \"gearboxes/6mt_road\""));
    EXPECT_TRUE(wrongKind.find("expected \"clutch\"") != std::string::npos);
}

TEST(loaded_sport_car_drives) {
    Vehicle car(load::loadCar(kData / "cars" / "sedan_rwd_sport.json", kData / "parts"));
    FlatGround ground;
    settle(car, ground, 3.0);
    car.inputs.throttle = 1.0;
    for (int i = 0; i < 5000; ++i) car.step(kDt, ground);
    EXPECT_TRUE(car.forwardSpeed() > 12.0);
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
    // Isolate the rollover physics: without bushing compliance the car can corner
    // right up to its tires' grip. (With realistic understeer the top-heavy car's
    // fronts give up first -- exactly how makers keep tall vehicles from tipping.)
    p.front.complianceSteer = p.rear.complianceSteer = 0.0;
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

// ---------------------------------------------------------------- suspension in corners
// Steady left turn at ~50 km/h, ~0.6 g.
static Vehicle steadyTurn(const VehicleParams& p, double steer = 0.09, double speed = 14.0) {
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 3.0);
    car.inputs.steer = steer / p.maxSteerAngle;
    for (int i = 0; i < 14000; ++i) {
        car.inputs.throttle = std::clamp(0.5 * (speed - car.forwardSpeed()), 0.0, 1.0);
        car.step(kDt, ground);
    }
    return car;
}

static Vec3 levelRight(const Vehicle& car) {
    Vec3 r = car.body.toWorldDir({0, 0, 1});
    r.y = 0.0;
    return r.normalized();
}

// Load transfer across an axle: (outside - inside) road load, N. Left turn: outside = right.
static double axleTransfer(const Vehicle& car, int left, int right) {
    return car.wheels[right].suspension.state.normalLoad - car.wheels[left].suspension.state.normalLoad;
}

TEST(load_transfer_balances_cornering_at_full_cg_height) {
    const Vehicle car = steadyTurn(noAero());
    const Vec3 cg = car.body.position, right = levelRight(car);
    // Roll moments about the CoM: vertical road loads vs sideways tire forces at the road.
    double fromLoads = 0.0, fromTires = 0.0, side = 0.0;
    for (const auto& w : car.wheels) {
        const auto& s = w.suspension.state;
        const Vec3 f = w.headingWorld * w.state.Fx - w.rightWorld * w.state.Fy;
        fromLoads += s.normalLoad * dot(s.contactPoint - cg, right);
        fromTires += dot(f, right) * (cg.y - s.contactPoint.y);
        side += dot(f, right);
    }
    EXPECT_TRUE(std::abs(side) > 0.5 * car.body.mass() * kG); // really cornering (> 0.5 g)
    // If tire forces were (wrongly) moved up to the roll centres, these would differ by ~15 %.
    EXPECT_NEAR(fromLoads / fromTires, -1.0, 0.02);
    const double latG = std::abs(side) / (car.body.mass() * kG);
    const double total = axleTransfer(car, FL, FR) + axleTransfer(car, RL, RR);
    std::printf("    (%.2f g: outside minus inside load %.0f N, textbook 2*m*a*h/t = %.0f N, roll %.1f deg)\n", latG,
                total, 2.0 * car.body.mass() * kG * latG * cg.y / car.params().trackFront, car.rollAngle() * 180 / kPi);
}

TEST(stiffer_front_bar_moves_load_transfer_forward_and_reduces_roll) {
    const VehicleParams base = noAero();
    VehicleParams stiff = base;
    stiff.front.antiRollBarRate *= 3.0;
    const Vehicle a = steadyTurn(base), b = steadyTurn(stiff);
    auto frontShare = [](const Vehicle& c) {
        const double f = axleTransfer(c, FL, FR), r = axleTransfer(c, RL, RR);
        return f / (f + r);
    };
    EXPECT_TRUE(frontShare(b) > frontShare(a) + 0.05);
    EXPECT_TRUE(std::abs(b.rollAngle()) < std::abs(a.rollAngle()));
    std::printf("    (front share of load transfer %.0f%% -> %.0f%%, roll %.2f -> %.2f deg)\n", frontShare(a) * 100,
                frontShare(b) * 100, a.rollAngle() * 180 / kPi, b.rollAngle() * 180 / kPi);
}

TEST(higher_roll_centres_reduce_body_roll) {
    const VehicleParams base = noAero();
    VehicleParams high = base;
    high.front.rollCenterHeight = high.rear.rollCenterHeight = 0.25;
    const Vehicle a = steadyTurn(base), b = steadyTurn(high);
    EXPECT_TRUE(std::abs(b.rollAngle()) < 0.8 * std::abs(a.rollAngle()));
}

TEST(outside_wheel_loses_negative_camber_in_a_corner) {
    const VehicleParams p = noAero();
    const Vehicle car = steadyTurn(p);
    // Left turn: the body rolls right; the outside (right) wheel leans out, the inside one leans in.
    EXPECT_TRUE(car.wheels[FR].state.camber > p.front.staticCamber);
    EXPECT_TRUE(car.wheels[FL].state.camber < p.front.staticCamber);
}

TEST(camber_thrust_pushes_toward_the_lean) {
    const TireModel tire;
    const TireParams& p = tire.params();
    const double Fz = p.nominalLoad, lean = 0.01; // ~0.6 degrees
    const double corneringStiffness = p.muLat * Fz * tire.curveLat().slopeAtZero() / std::tan(p.peakSlipAngle);
    const double expected = p.camberThrustRatio * corneringStiffness * lean;
    EXPECT_NEAR(tire.forces(0.0, 0.0, Fz, lean).Fy, expected, expected * 0.02);
    EXPECT_TRUE(tire.forces(0.0, 0.0, Fz, -lean).Fy < 0.0);
}

TEST(steering_goes_light_at_the_limit) {
    const TireModel tire;
    const TireParams& p = tire.params();
    const double Fz = p.nominalLoad;
    const TireForce mid = tire.forces(0.0, std::tan(0.3 * p.peakSlipAngle), Fz);
    const TireForce peak = tire.forces(0.0, std::tan(p.peakSlipAngle), Fz);
    EXPECT_TRUE(peak.Fy > mid.Fy);                    // more cornering force at the limit...
    EXPECT_TRUE(mid.trail * mid.Fy > 0.0);            // ...but the aligning torque that was there
    EXPECT_NEAR(peak.trail * peak.Fy, 0.0, 1e-9);     // has faded away: the steering goes light
}

// ---------------------------------------------------------------- proving ground
TEST(proving_acceleration_agrees_with_a_direct_run) {
    const proving::AccelerationResult r = proving::runAcceleration(VehicleParams{});
    Vehicle car; // the same launch, driven directly
    FlatGround ground;
    settle(car, ground, 2.0);
    car.inputs.throttle = 1.0;
    int steps = 0;
    while (car.forwardSpeed() < 100.0 / 3.6 && steps < 30000) {
        car.step(kDt, ground);
        ++steps;
    }
    EXPECT_NEAR(r.t0to100, steps * kDt, 0.01);
    EXPECT_TRUE(r.quarterMile > r.t0to100 && r.trapSpeed > 100.0);
    EXPECT_TRUE(r.t80to120 > 0.0);
}

TEST(proving_braking_distance_matches_its_own_deceleration) {
    const VehicleParams p;
    const proving::BrakingResult stamp = proving::runBraking(p, proving::BrakeStyle::Stamp);
    const double v0 = 100.0 / 3.6;
    EXPECT_NEAR(stamp.meanDecelG, v0 * v0 / (2.0 * stamp.distance) / kG, 1e-9);
    EXPECT_TRUE(stamp.wheelsLocked);
    EXPECT_TRUE(stamp.distance > 40.0 && stamp.distance < 55.0);
    EXPECT_TRUE(stamp.drift < 0.05); // a symmetric car stops dead straight
}

TEST(abs_beats_both_a_locked_stop_and_a_human_threshold_stop) {
    // One foot on one pedal through real (laggy) hydraulics can only hover around the
    // tires' peak; ABS works each wheel through fast valves. That is why it won.
    VehicleParams bare;
    VehicleParams withAbs;
    withAbs.abs = true;
    const auto locked = proving::runBraking(bare, proving::BrakeStyle::Stamp);
    const auto human = proving::runBraking(bare, proving::BrakeStyle::Threshold);
    const auto abs = proving::runBraking(withAbs, proving::BrakeStyle::Stamp);
    EXPECT_TRUE(abs.distance < locked.distance - 2.0);
    EXPECT_TRUE(abs.distance < human.distance - 2.0);
    EXPECT_TRUE(!human.wheelsLocked || human.distance < locked.distance + 8.0);
    std::printf("    (100-0 km/h: locked %.1f m, human threshold %.1f m, ABS %.1f m)\n", locked.distance,
                human.distance, abs.distance);
}

TEST(proving_skidpad_is_consistent_and_ranks_grip) {
    const proving::SkidpadResult base = proving::runSkidpad(VehicleParams{});
    VehicleParams grippy;
    // A grippier tire grips better both ways (cornering and traction): the open-diff
    // car's skidpad limit is set by inside-rear wheelspin as much as by cornering grip.
    grippy.wheelFront.tire.muLat = grippy.wheelRear.tire.muLat = 1.15;
    grippy.wheelFront.tire.muLong = grippy.wheelRear.tire.muLong = 1.20;
    const proving::SkidpadResult more = proving::runSkidpad(grippy);
    // Lateral acceleration on a circle is v^2 / R.
    const double v = base.speedKmh / 3.6;
    EXPECT_NEAR(base.maxLatG, v * v / base.radius / kG, 0.03);
    EXPECT_TRUE(base.maxLatG > 0.7 && base.maxLatG < 1.0);
    EXPECT_TRUE(more.maxLatG > base.maxLatG + 0.03);
    EXPECT_TRUE(base.steerDeg > base.ackermannDeg); // a road car understeers
}

TEST(understeer_gradient_is_in_the_range_of_real_cars) {
    // Production cars: about 2-3 deg/g (SAE 840561 survey: European cars 2.6 deg/g on
    // average). Bushing compliance steer supplies most of it, as on real cars; a
    // perfectly rigid 50/50 car would be nearly neutral.
    const proving::SkidpadResult real = proving::runSkidpad(VehicleParams{});
    VehicleParams rigid;
    rigid.front.complianceSteer = rigid.rear.complianceSteer = 0.0;
    const proving::SkidpadResult stiff = proving::runSkidpad(rigid);
    EXPECT_TRUE(real.understeerDegPerG > 1.5 && real.understeerDegPerG < 4.0);
    EXPECT_TRUE(stiff.understeerDegPerG < 0.6);
    // Compliance adds about cf * Wf/2 + cr * Wr/2 per g (each wheel's own force).
    const VehicleParams p;
    const double wf = p.mass * kG * (p.wheelbase - p.cgToFront) / p.wheelbase, wr = p.mass * kG - wf;
    const double predicted = (p.front.complianceSteer * wf / 2 + p.rear.complianceSteer * wr / 2) * 180.0 / kPi;
    EXPECT_NEAR(real.understeerDegPerG - stiff.understeerDegPerG, predicted, predicted * 0.25);
    std::printf("    (understeer: %.2f deg/g with compliance, %.2f rigid; predicted +%.2f)\n",
                real.understeerDegPerG, stiff.understeerDegPerG, predicted);
}

TEST(proving_dyno_matches_the_engine_part) {
    const VehicleParams p;
    const proving::DynoResult r = proving::runDyno(p);
    double best = 0.0;
    for (double rpm = 1000.0; rpm <= p.drivetrain.engine.redlineRpm; rpm += 250.0)
        best = std::max(best, p.drivetrain.engine.torqueCurve(rpm) * rpm * 2.0 * kPi / 60.0 / 1000.0);
    EXPECT_NEAR(r.peakPowerKw, best, 1e-9);
    EXPECT_NEAR(r.peakTorqueNm, 200.0, 1e-9);
    // At the tires, part of the power goes into spinning up the engine and wheels.
    EXPECT_TRUE(r.peakWheelPowerKw < r.peakPowerKw && r.peakWheelPowerKw > 0.8 * r.peakPowerKw);
}

// ---------------------------------------------------------------- moose test
TEST(moose_track_matches_iso_3888_2_table_1) {
    const proving::MooseTrack t = proving::mooseTrack(1.8); // 1.8 m wide car
    EXPECT_NEAR(t.total, 61.0, 1e-9);
    EXPECT_NEAR(t.right[0] - t.left[0], 1.1 * 1.8 + 0.25, 1e-9);   // section 1
    EXPECT_NEAR(t.right[2] - t.left[2], 1.8 + 1.0, 1e-9);          // section 3
    EXPECT_NEAR(t.right[4] - t.left[4], 3.0, 1e-9);                // section 5: 1.3*1.8+0.25 = 2.59 -> at least 3
    EXPECT_NEAR(t.left[0] - t.right[2], 1.0, 1e-9);                // lane offset
    EXPECT_NEAR(t.sectionLength[3], t.sectionLength[1] - 1.0, 1e-9); // section 4 is 1 m shorter than 2
}

TEST(moose_test_passes_slowly_and_finds_a_grip_limited_maximum) {
    const VehicleParams p;
    const proving::MooseRun slow = proving::runMooseAt(p, 50.0);
    EXPECT_TRUE(slow.passed);
    const proving::MooseResult r = proving::runMooseTest(p);
    EXPECT_TRUE(r.maxPassKmh >= 50.0 && r.firstFailKmh > r.maxPassKmh && r.firstFailKmh < 110.0);
    // The car, not the robot driver, sets the limit: at its best pass it is
    // using roughly all of its grip.
    EXPECT_TRUE(r.atMax.peakLatG > 0.85);
    std::printf("    (moose: passes %.0f km/h, fails %.0f km/h (%s), %.2f g at best)\n", r.maxPassKmh,
                r.firstFailKmh, r.failure.c_str(), r.atMax.peakLatG);
}

// ---------------------------------------------------------------- terrain and surfaces
// A long straight slope h = -grade * x (downhill toward +X), optionally with a bump.
static std::unique_ptr<HeightfieldGround> slopeGround(double grade, Surface surface = Surface::DryAsphalt,
                                                      double bumpAt = 1e9, double bumpHeight = 0.0) {
    const double spacing = 0.5;
    auto g = std::make_unique<HeightfieldGround>(801, 81, spacing, -200.0, -20.0);
    for (int j = 0; j < g->sizeZ(); ++j)
        for (int i = 0; i < g->sizeX(); ++i) {
            const double x = g->originX() + i * spacing;
            double h = -grade * x;
            if (x > bumpAt && x < bumpAt + 3.7) h += bumpHeight * 0.5 * (1 - std::cos(2 * kPi * (x - bumpAt) / 3.7));
            g->setHeight(i, j, h);
            g->setSurface(i, j, surface);
        }
    return g;
}

// Car resting on the slope at x, pitched to match it, brakes on.
static void placeOnSlope(Vehicle& car, const Ground& ground, double x, double grade) {
    const double pitch = -std::atan(grade); // nose down when the road falls toward +X
    const Vec3 n = Vec3{grade, 1.0, 0.0}.normalized();
    car.reset(Vec3{x, -grade * x, 0} + n * car.touchdownHeight(), Quat::fromAxisAngle({0, 0, 1}, pitch));
    car.inputs.brake = 1.0;
    for (int i = 0; i < 3000; ++i) car.step(kDt, ground);
}

TEST(heightfield_raycast_is_exact_on_a_plane) {
    const auto g = slopeGround(0.1);
    RayHit hit;
    EXPECT_TRUE(g->raycast({3.2, 5.0, 1.7}, {0, -1, 0}, 10.0, hit));
    EXPECT_NEAR(hit.point.y, -0.32, 1e-6);
    const Vec3 n = Vec3{0.1, 1.0, 0.0}.normalized();
    // Heights are stored as 32-bit floats (1.4 M points per world), so ~1e-7 precision.
    EXPECT_NEAR(hit.normal.x, n.x, 1e-6);
    EXPECT_NEAR(hit.normal.y, n.y, 1e-6);
}

TEST(car_rolls_down_a_hill_at_g_sin_theta) {
    const double grade = 0.10;
    const auto g = slopeGround(grade);
    const VehicleParams p = noAero();
    Vehicle car(p);
    placeOnSlope(car, *g, -150.0, grade);
    car.drivetrain.state.automatic = false;
    car.drivetrain.state.gear = 0; // neutral
    car.inputs.brake = 0.0;
    for (int i = 0; i < 1000; ++i) car.step(kDt, *g);
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 3000; ++i) car.step(kDt, *g);
    const double v1 = car.forwardSpeed();
    // a = g (sin t - Crr cos t) * m / (m + 4 I / R^2): gravity along the slope minus
    // rolling resistance, shared with the spinning wheels.
    const double th = std::atan(grade), R = car.wheels[0].radius();
    const double expected = kG * (std::sin(th) - p.wheelFront.tire.rollingResistance * std::cos(th)) * p.mass /
                            (p.mass + 4.0 * p.wheelFront.spinInertia / (R * R));
    EXPECT_NEAR((v1 - v0) / 3.0, expected, expected * 0.02);
}

TEST(brakes_hold_the_car_on_a_10_percent_hill) {
    const auto g = slopeGround(0.10);
    Vehicle car;
    placeOnSlope(car, *g, -150.0, 0.10);
    const Vec3 p0 = car.body.position;
    for (int i = 0; i < 3000; ++i) car.step(kDt, *g);
    EXPECT_NEAR((car.body.position - p0).length(), 0.0, 1e-3);
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 1e-3);
}

// Mean deceleration of a locked-wheel stop from 20 m/s on a flat surface.
static double lockedDecel(Surface s) {
    FlatGround ground(0.0, s);
    const VehicleParams p = noAero();
    Vehicle car(p);
    settle(car, ground, 2.0);
    launchAt(car, 20.0);
    car.inputs.brake = 1.0;
    int steps = 0;
    while (car.forwardSpeed() > 2.0 && steps < 30000) {
        car.step(kDt, ground);
        ++steps;
    }
    return (20.0 - car.forwardSpeed()) / (steps * kDt);
}

TEST(wet_road_braking_scales_with_surface_grip) {
    const double dry = lockedDecel(Surface::DryAsphalt), wet = lockedDecel(Surface::WetAsphalt);
    EXPECT_NEAR(wet / dry, surfaceProps(Surface::WetAsphalt).grip, 0.03);
    std::printf("    (locked-wheel braking: dry %.2f g, wet %.2f g, snow %.2f g)\n", dry / kG, wet / kG,
                lockedDecel(Surface::Snow) / kG);
}

TEST(gravel_adds_rolling_resistance) {
    FlatGround ground(0.0, Surface::Gravel);
    const VehicleParams p = noAero();
    Vehicle car(p);
    settle(car, ground, 2.0);
    launchAt(car, 15.0);
    for (int i = 0; i < 500; ++i) car.step(kDt, ground);
    const double v0 = car.forwardSpeed();
    for (int i = 0; i < 3000; ++i) car.step(kDt, ground);
    const double R = car.wheels[0].radius();
    const double crr = p.wheelFront.tire.rollingResistance + surfaceProps(Surface::Gravel).extraRollingResistance;
    const double expected = crr * p.mass * kG / (p.mass + 4.0 * p.wheelFront.spinInertia / (R * R));
    EXPECT_NEAR((v0 - car.forwardSpeed()) / 3.0, expected, expected * 0.03);
}

TEST(suspension_isolates_the_body_from_a_speed_hump) {
    // 7 cm hump at 40 km/h: the wheels must follow it, the body much less.
    const auto g = slopeGround(0.0, Surface::DryAsphalt, -100.0, 0.07);
    Vehicle car;
    car.reset({-130.0, car.touchdownHeight(), 0});
    for (int i = 0; i < 2000; ++i) car.step(kDt, *g);
    launchAt(car, 40.0 / 3.6);
    double bodyPeak = 0.0, wheelPeak = 0.0, prevBodyV = car.body.linearVelocity.y;
    double prevWheelY = car.wheels[FL].suspension.state.wheelCenterWorld.y, prevWheelV = 0.0;
    double bodyLow = 1e9, bodyHigh = -1e9;
    for (int i = 0; i < 4000; ++i) {
        car.step(kDt, *g);
        const double bv = car.body.linearVelocity.y;
        const double wy = car.wheels[FL].suspension.state.wheelCenterWorld.y, wv = (wy - prevWheelY) / kDt;
        if (i > 10) {
            bodyPeak = std::max(bodyPeak, std::abs(bv - prevBodyV) / kDt);
            wheelPeak = std::max(wheelPeak, std::abs(wv - prevWheelV) / kDt);
        }
        bodyLow = std::min(bodyLow, car.body.position.y);
        bodyHigh = std::max(bodyHigh, car.body.position.y);
        prevBodyV = bv;
        prevWheelY = wy;
        prevWheelV = wv;
    }
    EXPECT_TRUE(car.body.position.x > -90.0); // went over it
    EXPECT_TRUE(bodyPeak < 0.3 * wheelPeak);
    EXPECT_TRUE(bodyHigh - bodyLow < 0.07);   // the body rises less than the hump
    std::printf("    (hump: wheel %.1f g, body %.1f g peak vertical; body moved %.1f cm)\n", wheelPeak / kG,
                bodyPeak / kG, (bodyHigh - bodyLow) * 100);
}

TEST(generated_road_is_graded_and_drivable) {
    const world::RoadWorld w = world::buildRoadWorld();
    double steepest = 0.0;
    for (size_t k = 1; k < w.centerline.size(); ++k) {
        const Vec3 d = w.centerline[k] - w.centerline[k - 1];
        steepest = std::max(steepest, std::abs(d.y) / std::hypot(d.x, d.z));
    }
    EXPECT_TRUE(steepest <= w.maxGrade + 0.005);
    // A car placed at the start settles on asphalt with all four wheels down.
    Vehicle car;
    car.reset(w.start + Vec3{0, car.touchdownHeight() + 0.05, 0}, w.startHeading);
    for (int i = 0; i < 3000; ++i) {
        car.inputs.brake = 1.0;
        car.step(kDt, *w.ground);
    }
    for (const auto& wh : car.wheels) {
        EXPECT_TRUE(wh.suspension.state.contact);
        EXPECT_TRUE(wh.suspension.state.surface == Surface::DryAsphalt);
    }
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 0.01);
    std::printf("    (road: steepest grade %.1f %%)\n", steepest * 100);
}

// Drive the whole generated road with the robot driver (same input smoothing as
// the visualizer). Returns the worst body sideslip seen above 3 m/s, in degrees;
// negative if the car left the road or never finished.
static double driveTheRoad(Weather weather, const VehicleParams& p = {}) {
    world::RoadWorld w = world::buildRoadWorld();
    w.ground->setWeather(weather);
    Vehicle car(p);
    car.reset(w.start + Vec3{0, car.touchdownHeight() + 0.15, 0}, w.startHeading);
    world::RoadDriver driver;
    auto approach = [](double cur, double target, double up, double down) {
        const double rate = (std::abs(target) > std::abs(cur) && target * cur >= 0.0) ? up : down;
        const double d = target - cur, step = rate * kDt;
        return std::abs(d) <= step ? target : cur + std::copysign(step, d);
    };
    double worst = 0.0;
    for (int i = 0; i < 300000; ++i) { // careful snow driving is slow: allow 5 minutes
        double thr = 0.0, brk = 0.0, str = 0.0;
        driver.drive(car, w, thr, brk, str);
        car.inputs.throttle = approach(car.inputs.throttle, thr, 3.0, 6.0);
        car.inputs.brake = approach(car.inputs.brake, brk, 3.0, 6.0);
        car.inputs.steer = approach(car.inputs.steer, str, 1.8, 3.0);
        car.step(kDt, *w.ground);
        if (car.forwardSpeed() > 3.0) {
            Vec3 fwd = car.body.toWorldDir({1, 0, 0}), left = car.body.toWorldDir({0, 0, -1});
            fwd.y = left.y = 0.0;
            const Vec3 v = car.body.linearVelocity;
            worst = std::max(worst, std::abs(std::atan2(dot(v, left.normalized()), dot(v, fwd.normalized()))) * 180.0 / kPi);
        }
        if (std::abs(driver.crossTrack) > 2.5) { // a wheel's width off the lane: off the road
            std::printf("    (left the lane at t=%.1f s, x=%.0f m, %.0f km/h, %.1f m off)\n", i * kDt,
                        car.body.position.x, car.forwardSpeed() * 3.6, driver.crossTrack);
            return -1.0;
        }
        if (driver.finished(w)) return worst;
    }
    return -1.0;
}

TEST(robot_driver_completes_the_road_dry_wet_and_snow_without_sliding) {
    // The driver asks for about half the grip, so the car must stay composed:
    // body sideslip of a road car at that level stays within a few degrees.
    for (Weather wx : {Weather::Dry, Weather::Wet, Weather::Snow}) {
        const double slip = driveTheRoad(wx);
        EXPECT_TRUE(slip >= 0.0 && slip < 4.0);
        std::printf("    (%s: worst body slip %.1f deg)\n",
                    wx == Weather::Dry ? "dry" : wx == Weather::Wet ? "wet" : "snow", slip);
    }
}

TEST(automatic_never_downshifts_into_an_over_rev) {
    // Hard braking from 100 km/h in 4th with balanced, non-ABS brakes: wheels lock,
    // and the automatic must still pick gears by road speed, never past the redline.
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 2.0);
    cruiseInGear(car, 100.0 / 3.6, 4);
    car.drivetrain.state.automatic = true;
    car.inputs.brake = 1.0;
    double maxRpm = 0.0;
    for (int i = 0; i < 6000; ++i) {
        car.step(kDt, ground);
        maxRpm = std::max(maxRpm, car.drivetrain.rpm());
    }
    EXPECT_TRUE(maxRpm < p.drivetrain.engine.redlineRpm);
}

TEST(manual_mode_still_allows_any_shift) {
    // The "no protections" rule: the driver may still select 1st at speed in manual.
    const VehicleParams p = noAero();
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 2.0);
    cruiseInGear(car, 150.0 / 3.6, 5);
    car.inputs.shiftRequest = -4;
    for (int i = 0; i < 10; ++i) car.step(kDt, ground);
    EXPECT_TRUE(car.drivetrain.state.gear == 1);
}

// ---------------------------------------------------------------- brakes and real-architecture ABS
TEST(brake_pressure_builds_through_the_hydraulics) {
    Vehicle car; // parked: plain hydraulics, no ABS involvement
    FlatGround ground;
    settle(car, ground, 1.0);
    car.inputs.brake = 1.0;
    const double lag = car.params().brakeLag;
    for (int i = 0; i < static_cast<int>(lag / kDt); ++i) car.step(kDt, ground);
    EXPECT_NEAR(car.brakes.channels[FL].pressure, 1.0 - std::exp(-1.0), 0.03); // 63 % after one time constant
}

struct AbsStop { double distance, cyclesPerSec, meanSlip, heading, drift, maxSteerDeg; bool locked; };

// Full pedal from `kmh` to 10 km/h with ABS, on `ground`. Slip is the true slip of FL.
static AbsStop absStop(const Ground& ground, double kmh = 100.0, bool driverCorrects = false) {
    VehicleParams p = noAero();
    p.abs = true;
    Vehicle car(p);
    car.reset({0, car.touchdownHeight(), 0});
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    launchAt(car, kmh / 3.6);
    car.inputs.brake = 1.0;
    AbsStop r{};
    const Vec3 start = car.body.position;
    const Vec3 fwd0 = car.body.toWorldDir({1, 0, 0});
    double prevP = 1.0, slipSum = 0.0;
    bool releasing = false;
    int releases = 0, n = 0, steps = 0;
    while (car.forwardSpeed() > 10.0 / 3.6 && steps < 30000) {
        if (driverCorrects) { // counter-steer against any yaw, as a driver would (and R13-H allows)
            const Vec3 f = car.body.toWorldDir({1, 0, 0});
            const double yaw = std::atan2(cross(fwd0, f).y, dot(fwd0, f));
            car.inputs.steer = std::clamp((-2.0 * yaw - 0.3 * car.body.angularVelocity.y) / car.params().maxSteerAngle,
                                          -1.0, 1.0);
            r.maxSteerDeg = std::max(r.maxSteerDeg, std::abs(car.wheels[FL].state.steerAngle) * 180.0 / kPi);
        }
        car.step(kDt, ground);
        ++steps;
        const double pr = car.brakes.channels[FL].pressure;
        if (pr < prevP - 1e-9 && !releasing) { ++releases; releasing = true; }
        if (pr > prevP + 1e-9) releasing = false;
        prevP = pr;
        const auto& s = car.wheels[FL].state;
        if (steps > 300) { slipSum += (s.vLong - s.omega * car.wheels[FL].radius()) / std::abs(s.vLong); ++n; }
        for (const auto& w : car.wheels) r.locked = r.locked || w.state.locked;
    }
    r.distance = (car.body.position - start).length();
    r.cyclesPerSec = releases / (steps * kDt);
    r.meanSlip = slipSum / n;
    r.heading = std::acos(std::clamp(dot(fwd0, car.body.toWorldDir({1, 0, 0})), -1.0, 1.0)) * 180.0 / kPi;
    r.drift = std::abs(car.body.position.z - start.z);
    return r;
}

TEST(abs_pulses_like_a_real_system_and_holds_peak_slip) {
    FlatGround dry;
    const AbsStop s = absStop(dry);
    EXPECT_TRUE(!s.locked);
    EXPECT_TRUE(s.cyclesPerSec > 4.0 && s.cyclesPerSec < 20.0); // real ABS: about 5-15 pulses a second
    EXPECT_TRUE(s.meanSlip > 0.04 && s.meanSlip < 0.12);        // near the tire's peak (~10 %)
    EXPECT_TRUE(s.distance < 42.0);                              // 100 -> 10 km/h; real ABS cars ~36-41 m to 0
    std::printf("    (ABS dry: %.1f m, %.1f pulses/s, mean slip %.1f %%)\n", s.distance, s.cyclesPerSec, s.meanSlip * 100);
}

TEST(abs_stopping_distance_scales_with_road_grip) {
    FlatGround dry, wet(0.0, Surface::WetAsphalt), snow(0.0, Surface::Snow);
    const double d = absStop(dry).distance, w = absStop(wet).distance, s = absStop(snow).distance;
    EXPECT_NEAR(w / d, 1.0 / surfaceProps(Surface::WetAsphalt).grip, 0.15);
    EXPECT_NEAR(s / d, 1.0 / surfaceProps(Surface::Snow).grip, 0.6);
    std::printf("    (ABS 100->10 km/h: dry %.1f m, wet %.1f m, snow %.1f m)\n", d, w, s);
}

// Left wheels on ice, right wheels on dry asphalt.
struct SplitGround final : Ground {
    bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const override {
        if (!FlatGround().raycast(origin, dir, maxDistance, hit)) return false;
        hit.surface = hit.point.z < 0.0 ? Surface::Ice : Surface::DryAsphalt;
        return true;
    }
};

// Brake from `kmh` IN GEAR (as when driving: automatic, clutch engaged) with the
// visualizer's progressive pedal (25 % at once, +1 per s). Returns metres to stop.
static double stopInGear(double kmh, bool abs, double* worstFalseSlip = nullptr) {
    VehicleParams p = noAero();
    p.abs = abs;
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 2.0);
    cruiseInGear(car, kmh / 3.6, 3);
    car.drivetrain.state.automatic = true;
    const double x0 = car.body.position.x;
    double t = 0.0;
    while (car.forwardSpeed() > 0.05 && t < 15.0) {
        car.inputs.brake = std::min(1.0, 0.25 + t);
        car.step(kDt, ground);
        t += kDt;
        // The ABS must never believe in slip that isn't there (that holds the brakes off).
        if (worstFalseSlip && car.forwardSpeed() > 3.0)
            for (size_t i = 0; i < 4; ++i) {
                const auto& w = car.wheels[i].state;
                const double trueSlip = (w.vLong - w.omega * car.wheels[i].radius()) / w.vLong;
                *worstFalseSlip = std::max(*worstFalseSlip, car.brakes.channels[i].slip - std::max(trueSlip, 0.0));
            }
    }
    return car.body.position.x - x0;
}

TEST(brakes_bite_hard_from_any_speed_in_gear) {
    // Regression: the ABS speed estimate once drifted a few km/h high mid-stop, so the
    // ABS saw slip that wasn't there and held the brakes off: the car just rolled.
    double falseSlip = 0.0;
    const double d17 = stopInGear(17.0, true, &falseSlip), d100 = stopInGear(100.0, true, &falseSlip);
    EXPECT_TRUE(d17 < 2.5);            // ~0.7 g even with the progressive pedal
    EXPECT_TRUE(d100 < 46.0);          // in gear, with the pedal ramp
    EXPECT_TRUE(falseSlip < 0.05);     // estimate never more than 5 % above the truth
    // ABS should match or beat locked wheels from speed, and not be much worse slowly.
    EXPECT_TRUE(d100 < stopInGear(100.0, false));
    EXPECT_TRUE(stopInGear(30.0, true) < stopInGear(30.0, false) * 1.1);
    std::printf("    (in gear, progressive pedal: 17 km/h %.2f m, 100 km/h %.1f m; worst false slip %.1f %%)\n", d17, d100,
                falseSlip * 100);
}

TEST(abs_split_grip_stop_is_controllable) {
    // One side on ice, the other on asphalt: braking twists the car toward the grippy
    // side. Real ABS makes that controllable (rear select-low, front yaw-moment build-up
    // delay) and relies on the driver counter-steering, as the R13-H regulation test
    // allows. With a driver's correction the car must stay in its lane, pointing ahead.
    SplitGround split;
    const AbsStop s = absStop(split, 80.0, true);
    EXPECT_TRUE(!s.locked);
    EXPECT_TRUE(s.heading < 10.0);
    EXPECT_TRUE(s.drift < 1.75);      // half a lane
    EXPECT_TRUE(s.maxSteerDeg < 8.0); // a modest correction at the road wheels
    std::printf("    (split grip 80 km/h with correction: turned %.1f deg, drifted %.1f m, steer up to %.1f deg, %.1f m)\n",
                s.heading, s.drift, s.maxSteerDeg, s.distance);
}

// ---------------------------------------------------------------- ABS
TEST(abs_stops_shorter_without_locking) {
    VehicleParams bare;
    VehicleParams withAbs;
    withAbs.abs = true;
    const auto locked = proving::runBraking(bare, proving::BrakeStyle::Stamp);
    const auto abs = proving::runBraking(withAbs, proving::BrakeStyle::Stamp);
    EXPECT_TRUE(locked.wheelsLocked);
    EXPECT_TRUE(!abs.wheelsLocked);
    EXPECT_TRUE(abs.distance < locked.distance - 2.0);
    std::printf("    (100-0 km/h full pedal: locked %.1f m, ABS %.1f m)\n", locked.distance, abs.distance);
}

// Full brakes at 80 km/h while steering left: how far does the car turn in 1.5 s?
static double headingChangeWhileBraking(bool abs) {
    VehicleParams p = noAero();
    p.abs = abs;
    Vehicle car(p);
    FlatGround ground;
    settle(car, ground, 2.0);
    launchAt(car, 80.0 / 3.6);
    for (int i = 0; i < 200; ++i) car.step(kDt, ground);
    const Vec3 before = car.body.toWorldDir({1, 0, 0});
    car.inputs.brake = 1.0;
    car.inputs.steer = 0.3;
    for (int i = 0; i < 1500; ++i) car.step(kDt, ground);
    const Vec3 after = car.body.toWorldDir({1, 0, 0});
    return std::acos(std::clamp(dot(before, after), -1.0, 1.0)) * 180.0 / kPi;
}

TEST(abs_keeps_the_car_steerable_under_full_braking) {
    const double locked = headingChangeWhileBraking(false), abs = headingChangeWhileBraking(true);
    // Locked fronts can't steer: the car ploughs on (only the yaw it already had).
    // With ABS the fronts keep rolling, so they still steer.
    EXPECT_TRUE(abs > 5.0 * locked && abs > 15.0);
    std::printf("    (turned while braking: locked %.1f deg, ABS %.1f deg)\n", locked, abs);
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
