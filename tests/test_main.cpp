// Physics validation tests: every module must reproduce known analytic
// results before it is allowed to "feel" right. No external deps.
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
    car.reset({0, 0.9, 0});
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 0; i < n; ++i) car.step(kDt, ground);
    return car;
}

TEST(static_sag_matches_hookes_law) {
    const Vehicle car = settledCar(10.0);
    const double k = car.wheels[0].params.springRate;
    const double expected = car.body.mass() * kG / (4.0 * k);
    for (const auto& w : car.wheels) {
        EXPECT_TRUE(w.state.contact);
        EXPECT_NEAR(w.state.compression, expected, expected * 0.01);
        EXPECT_NEAR(w.state.force, car.body.mass() * kG / 4.0, 5.0);
    }
    EXPECT_NEAR(car.body.linearVelocity.length(), 0.0, 1e-4);
}

TEST(wheel_loads_sum_to_weight) {
    const Vehicle car = settledCar(10.0);
    double total = 0.0;
    for (const auto& w : car.wheels) total += w.state.force;
    EXPECT_NEAR(total, car.body.mass() * kG, 1.0);
}

TEST(heave_frequency_matches_spring_mass) {
    // Undamped heave: f = (1/2pi) * sqrt(4k / m).
    VehicleParams p;
    p.front.damperBump = p.front.damperRebound = 0.0;
    p.rear.damperBump = p.rear.damperRebound = 0.0;
    Vehicle car(p);
    FlatGround ground;
    car.reset({0, 0.9, 0});
    for (int i = 0; i < 3000; ++i) car.step(kDt, ground); // fall & start oscillating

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
