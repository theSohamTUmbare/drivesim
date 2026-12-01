#include "drive/Drivetrain.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace drive {

namespace {

constexpr double kRadPerSecToRpm = 60.0 / (2.0 * std::numbers::pi);
constexpr double kRpmToRadPerSec = 1.0 / kRadPerSecToRpm;

double smoothstep(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

// ---------------------------------------------------------------------------
// Sequential-impulse solver for rotating parts.
//
// Every connection is a velocity rule  J·omega = 0  with a torque budget
// [lo, hi] (as an impulse per step). Iterating the rules (Gauss-Seidel) and
// clamping each one's accumulated impulse to its budget gives exact rigid
// coupling while the budget holds, and friction-limited slip when it doesn't.
// One mechanism covers clutches, brakes, locked and limited-slip diffs.
// ---------------------------------------------------------------------------
constexpr int kEngine = 4; // DOFs 0..3 are the wheels
constexpr int kDofs = 5;

struct Row {
    std::array<int, 3> dof{-1, -1, -1};
    std::array<double, 3> J{0, 0, 0};
    double lo = 0.0, hi = 0.0; // impulse budget
    double lambda = 0.0;       // accumulated impulse
    double invK = 0.0;         // 1 / (J M^-1 J^T)
};

struct Solver {
    std::array<double, kDofs> omega{};
    std::array<double, kDofs> invI{};
    std::array<Row, 8> rows{};
    int count = 0;

    Row& add(std::initializer_list<std::pair<int, double>> terms, double lo, double hi) {
        Row& r = rows.at(static_cast<size_t>(count++));
        r = Row{};
        int k = 0;
        double K = 0.0;
        for (const auto& [dof, j] : terms) {
            r.dof.at(static_cast<size_t>(k)) = dof;
            r.J.at(static_cast<size_t>(k)) = j;
            K += j * j * invI.at(static_cast<size_t>(dof));
            ++k;
        }
        r.lo = lo;
        r.hi = hi;
        r.invK = K > 0.0 ? 1.0 / K : 0.0;
        return r;
    }

    void solve(int iterations) {
        for (int it = 0; it < iterations; ++it) {
            for (int i = 0; i < count; ++i) {
                Row& r = rows.at(static_cast<size_t>(i));
                double v = 0.0;
                for (size_t k = 0; k < 3; ++k)
                    if (r.dof[k] >= 0) v += r.J[k] * omega.at(static_cast<size_t>(r.dof[k]));
                const double target = std::clamp(r.lambda - v * r.invK, r.lo, r.hi);
                const double d = target - r.lambda;
                r.lambda = target;
                for (size_t k = 0; k < 3; ++k)
                    if (r.dof[k] >= 0) {
                        const auto idx = static_cast<size_t>(r.dof[k]);
                        omega.at(idx) += invI.at(idx) * r.J[k] * d;
                    }
            }
        }
    }
};

} // namespace

DrivetrainParams defaultDrivetrain() {
    DrivetrainParams p;
    // 2.0 L NA inline-4: ~200 N·m at 4000 rpm, ~113 kW (152 hp) at 6000 rpm.
    p.engine.torqueCurve = Curve({{1000, 150}, {2000, 175}, {3000, 190}, {4000, 200},
                                  {5000, 195}, {6000, 180}, {6800, 160}, {7200, 140}});
    p.engine.motoringCurve = Curve({{0, -10}, {1000, -15}, {3000, -25}, {5000, -38}, {7000, -55}});
    return p;
}

Drivetrain::Drivetrain(const DrivetrainParams& p) : m_p(p) { reset(); }

void Drivetrain::reset() {
    const bool automatic = state.automatic;
    state = {};
    state.automatic = automatic;
    state.engineOmega = m_p.engine.idleRpm * kRpmToRadPerSec;
    state.gear = automatic ? 1 : 0;
    m_pendingShift = 0;
    m_prevInputTorque = 0.0;
}

double Drivetrain::rpm() const { return state.engineOmega * kRadPerSecToRpm; }

int Drivetrain::drivenLeft() const { return m_p.layout == DriveLayout::RearWheelDrive ? 2 : 0; }
int Drivetrain::drivenRight() const { return m_p.layout == DriveLayout::RearWheelDrive ? 3 : 1; }

double Drivetrain::totalRatio() const {
    const auto& g = m_p.gearbox;
    if (state.gear == 0) return 0.0;
    const double gearRatio = state.gear < 0 ? -g.reverseRatio : g.ratios.at(static_cast<size_t>(state.gear - 1));
    return gearRatio * m_p.differential.finalDrive;
}

double Drivetrain::engineTorqueAt(double rpm, double throttle) const {
    if (rpm <= 0.0) return 0.0;
    // Full-throttle (dyno) torque blended with closed-throttle engine braking.
    return throttle * m_p.engine.torqueCurve(rpm) + (1.0 - throttle) * m_p.engine.motoringCurve(rpm);
}

void Drivetrain::beginShift(int gear) {
    state.gear = gear;
    state.shiftTimer = m_p.gearbox.shiftTime;
    m_timeInGear = 0.0;
    state.clutchLocked = false;
    state.clutchEngagement = 0.0;
}

double Drivetrain::roadRpm(int gear, double forwardSpeed, double wheelRadius) const {
    if (gear == 0) return 0.0;
    const auto& g = m_p.gearbox;
    const double ratio = gear < 0 ? g.reverseRatio : g.ratios.at(static_cast<size_t>(gear - 1));
    return std::abs(forwardSpeed) / wheelRadius * ratio * m_p.differential.finalDrive * kRadPerSecToRpm;
}

void Drivetrain::updateGearbox(double dt, double outputRpm, double forwardSpeed, double wheelRadius, double driverThrottle) {
    const int top = static_cast<int>(m_p.gearbox.ratios.size());
    const int request = m_pendingShift;
    m_pendingShift = 0;

    if (state.shiftTimer > 0.0) {
        state.shiftTimer = std::max(0.0, state.shiftTimer - dt);
        return;
    }
    m_timeInGear += dt;
    // Shift schedule: gentle driving shifts early (low revs), flat out shifts late.
    // The pedal is smoothed over ~0.5 s so a quick lift or stab doesn't cause a shift.
    m_shiftPedal += (std::clamp(driverThrottle, 0.0, 1.0) - m_shiftPedal) * std::min(1.0, dt / 0.5);
    const auto& gb = m_p.gearbox;
    const double upRpm = gb.lightUpshiftRpm + (gb.autoUpshiftRpm - gb.lightUpshiftRpm) * m_shiftPedal;
    const double downRpm0 = gb.lightDownshiftRpm + (gb.autoDownshiftRpm - gb.lightDownshiftRpm) * m_shiftPedal;
    const bool stopped = std::abs(forwardSpeed) < 1.0;

    if (!state.automatic) {
        if (request != 0) {
            const int target = std::clamp(state.gear + request, -1, top);
            // Reverse only engages at (near) standstill, like a real synchro-less reverse.
            if (target != state.gear && (target >= 0 || stopped)) beginShift(target);
        }
        return;
    }

    // Automatic: the selector (D / R) changes only at a standstill.
    if (request < 0 && state.gear >= 0 && stopped) { beginShift(-1); return; }
    if (request > 0 && state.gear <= 0 && stopped) { beginShift(1); return; }
    if (state.gear < 1) return;

    if (stopped && state.gear > 1) { beginShift(1); return; }
    // Like a real transmission controller, hold each gear at least 1 s, so
    // wheelspin (revs up -> upshift -> road speed low -> downshift) can't make it hunt.
    if (m_timeInGear < 1.0) return;
    // Upshift on engine revs. Downshift on the car's road speed, never on the
    // driven wheels alone (they can be locked or spinning), and never into a gear
    // whose revs would go past the upshift point: the robot shifter must not
    // choose a gear that over-revs. (Manual mode still lets the driver do anything.)
    const double downRpm = roadRpm(state.gear - 1, forwardSpeed, wheelRadius);
    if (state.clutchLocked && outputRpm > upRpm && state.gear < top) {
        beginShift(state.gear + 1);
    } else if (state.gear > 1 && !stopped && roadRpm(state.gear, forwardSpeed, wheelRadius) < downRpm0 &&
               downRpm < gb.autoUpshiftRpm) {
        beginShift(state.gear - 1);
    }
}

void Drivetrain::updateClutch(double dt, double driverThrottle) {
    // Automatic clutch (a driver aid; the clutch's friction physics is real).
    const double idle = m_p.engine.idleRpm;
    const double r = rpm();
    if (state.gear == 0 || state.shiftTimer > 0.0) {
        state.clutchEngagement = 0.0;
        state.clutchLocked = false;
        return;
    }
    if (state.clutchLocked) {
        state.clutchEngagement = 1.0;
        if (r < idle + 100.0) { // open at once, before the engine stalls
            state.clutchLocked = false;
            state.clutchEngagement = 0.0;
        }
        return;
    }
    // Launch / re-engage: bite progressively as revs rise. More throttle = launch at higher revs.
    const double window = 500.0 + 1500.0 * std::clamp(driverThrottle, 0.0, 1.0);
    const double target = smoothstep((r - (idle + 150.0)) / window);
    const double rate = target > state.clutchEngagement ? 6.0 : 12.0; // per second
    const double d = target - state.clutchEngagement;
    state.clutchEngagement += std::clamp(d, -rate * dt, rate * dt);

    // Lock only once synchronised AND running above idle: at a standstill a
    // stalled engine and locked wheels also "match" (both at 0), which must
    // never count as synchronised.
    if (state.clutchEngagement > 0.98 && std::abs(state.clutchSlip) < 3.0 && r > idle + 150.0) {
        state.clutchLocked = true;
        state.clutchEngagement = 1.0;
    }
}

void Drivetrain::step(double dt, std::array<Wheel, 4>& wheels, double driverThrottle, double forwardSpeed) {
    const int L = drivenLeft(), R = drivenRight();
    const double carrier = 0.5 * (wheels.at(static_cast<size_t>(L)).state.omega +
                                  wheels.at(static_cast<size_t>(R)).state.omega);

    // ---- controls: gear selection, clutch
    const double wheelRadius = wheels.at(static_cast<size_t>(L)).radius();
    updateGearbox(dt, std::abs(carrier * totalRatio()) * kRadPerSecToRpm, forwardSpeed, wheelRadius, driverThrottle);
    updateClutch(dt, driverThrottle);
    const double G = totalRatio();

    // ---- engine torque: driver throttle, idle control, rev limiter, shift cut
    const double r = rpm();
    double thr = std::clamp(driverThrottle, 0.0, 1.0);
    if (state.shiftTimer > 0.0) {
        // Clutch open while the gear changes: the shift actuator matches the
        // engine to the new gear's road speed (a throttle blip on downshifts), so
        // re-engaging does not jerk the driven wheels. Capped below the redline.
        const double target = std::min(roadRpm(state.gear, forwardSpeed, wheelRadius), m_p.engine.redlineRpm - 200.0);
        thr = state.gear != 0 ? std::clamp(0.004 * (target - r), 0.0, 1.0) : 0.0;
    }
    thr = std::max(thr, std::clamp(0.002 * (m_p.engine.idleRpm - r), 0.0, 0.4)); // idle control
    if (r > m_p.engine.redlineRpm) state.limiter = true;
    else if (r < m_p.engine.redlineRpm - 150.0) state.limiter = false;
    if (state.limiter) thr = 0.0;
    state.throttle = thr;
    state.engineTorque = engineTorqueAt(r, thr);

    // ---- free integration: each part with its own torques
    Solver s;
    for (size_t i = 0; i < 4; ++i) {
        const Wheel& w = wheels.at(i);
        s.invI.at(i) = 1.0 / w.params.spinInertia;
        // The road pushes back on the wheel through the tire.
        s.omega.at(i) = w.state.omega - w.state.Fx * w.radius() * s.invI.at(i) * dt;
    }
    s.invI.at(kEngine) = 1.0 / m_p.engine.inertia;
    s.omega.at(kEngine) = state.engineOmega + state.engineTorque * s.invI.at(kEngine) * dt;

    // ---- connections (velocity rules with torque budgets)
    // Brakes + rolling resistance + drivetrain friction: drive wheel speed to
    // zero, limited by friction torque. Gear-mesh and bearing losses scale with
    // the torque being transmitted (last step's), and always oppose rotation, so
    // they cost power when driving and add to engine braking when coasting.
    const double loss = 1.0 - m_p.gearbox.efficiency * m_p.differential.efficiency;
    for (int i = 0; i < 4; ++i) {
        const Wheel& w = wheels.at(static_cast<size_t>(i));
        const bool driven = i == L || i == R;
        const double friction = driven && G != 0.0 ? loss * std::abs(w.state.driveTorque) : 0.0;
        const double cap =
            (w.state.brakeTorque + w.state.rollingResistance * w.state.Fz * w.radius() + friction) * dt;
        s.add({{i, 1.0}}, -cap, cap);
    }
    // Clutch + gearbox + open-diff kinematics: engine = G * average(driven wheels).
    // Equal weights on both wheels = equal torque split (what an open diff does).
    int clutchRow = -1;
    const double clutchCap = state.clutchEngagement * m_p.clutch.maxTorque * dt;
    if (G != 0.0 && clutchCap > 0.0) {
        clutchRow = s.count;
        s.add({{kEngine, 1.0}, {L, -0.5 * G}, {R, -0.5 * G}}, -clutchCap, clutchCap);
    }
    // Differential locking between the driven wheels.
    int diffRow = -1;
    const auto& diff = m_p.differential;
    if (diff.type == DiffType::Locked) {
        diffRow = s.count;
        const double inf = std::numeric_limits<double>::infinity();
        s.add({{L, 1.0}, {R, -1.0}}, -inf, inf);
    } else if (diff.type == DiffType::ClutchLsd) {
        diffRow = s.count;
        const double cap = (diff.preloadTorque + diff.lockRatio * m_prevInputTorque) * dt;
        s.add({{L, 1.0}, {R, -1.0}}, -cap, cap);
    }

    s.solve(16);

    // ---- write back
    for (size_t i = 0; i < 4; ++i) wheels.at(i).state.omega = s.omega.at(i);
    state.engineOmega = std::max(0.0, s.omega.at(kEngine)); // a crank can't turn backwards

    const double clutchImpulse = clutchRow >= 0 ? s.rows.at(static_cast<size_t>(clutchRow)).lambda : 0.0;
    const double diffImpulse = diffRow >= 0 ? s.rows.at(static_cast<size_t>(diffRow)).lambda : 0.0;
    state.clutchTorque = -clutchImpulse / dt;  // + = engine driving the wheels
    m_prevInputTorque = std::abs(state.clutchTorque * G);
    for (auto& w : wheels) w.state.driveTorque = 0.0;
    wheels.at(static_cast<size_t>(L)).state.driveTorque = (-0.5 * G * clutchImpulse + diffImpulse) / dt;
    wheels.at(static_cast<size_t>(R)).state.driveTorque = (-0.5 * G * clutchImpulse - diffImpulse) / dt;

    const double carrierAfter = 0.5 * (s.omega.at(static_cast<size_t>(L)) + s.omega.at(static_cast<size_t>(R)));
    state.clutchSlip = G != 0.0 ? state.engineOmega - G * carrierAfter : 0.0;
}

} // namespace drive
