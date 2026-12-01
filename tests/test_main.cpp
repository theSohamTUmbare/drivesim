// Physics validation tests: every module must reproduce known analytic
// results before it is allowed to "feel" right. No external deps.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "drive/RigidBody.h"
#include "drive/Simulation.h"
#include "drive/Vehicle.h"
#include "drive/load/CarLoader.h"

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
