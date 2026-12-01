#include "drive/proving/Proving.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace drive::proving {

namespace {

constexpr double kDt = 1.0 / 1000.0;
constexpr double kG = 9.81;
constexpr double kPi = std::numbers::pi;
constexpr double kRadPerSecToRpm = 60.0 / (2.0 * kPi);

// A car resting on its wheels at the origin, heading +X.
Vehicle settledCar(const VehicleParams& p, const Ground& ground) {
    Vehicle car(p);
    car.reset({0, car.touchdownHeight(), 0});
    for (int i = 0; i < 2000; ++i) car.step(kDt, ground);
    return car;
}

// Rolling straight at `speed`, wheels turning with the road.
void setRolling(Vehicle& car, double speed) {
    car.body.linearVelocity = car.body.toWorldDir({speed, 0, 0});
    for (auto& w : car.wheels) w.state.omega = speed / w.radius();
}

// Rolling at `speed` in the tallest gear that keeps the engine above minRpm,
// clutch engaged, engine matched to the wheels.
void setCruising(Vehicle& car, double speed, bool automatic, double minRpm = 2500.0, int maxGear = 99) {
    setRolling(car, speed);
    auto& d = car.drivetrain;
    const auto& gb = car.params().drivetrain.gearbox;
    const double finalDrive = car.params().drivetrain.differential.finalDrive;
    const double wheelOmega = speed / car.wheels[d.drivenLeft()].radius();
    int gear = 1;
    for (int g = 1; g <= static_cast<int>(gb.ratios.size()) && g <= maxGear; ++g)
        if (wheelOmega * gb.ratios[static_cast<size_t>(g - 1)] * finalDrive * kRadPerSecToRpm >= minRpm) gear = g;
    d.state.automatic = automatic;
    d.state.gear = gear;
    d.state.clutchLocked = true;
    d.state.clutchEngagement = 1.0;
    d.state.engineOmega = wheelOmega * d.totalRatio();
}

void setNeutral(Vehicle& car) {
    car.drivetrain.state.automatic = false;
    car.drivetrain.state.gear = 0;
}

// Driver skill: hold a speed with throttle, lift and brake when too fast.
void holdSpeed(Vehicle& car, double target) {
    const double err = target - car.forwardSpeed();
    car.inputs.throttle = std::clamp(0.6 * err + 0.15, 0.0, 1.0);
    car.inputs.brake = err < -0.5 ? std::clamp(-0.3 * err, 0.0, 1.0) : 0.0;
}

Vec3 flat(Vec3 v) {
    v.y = 0.0;
    return v.normalized();
}

} // namespace

// ---------------------------------------------------------------- acceleration
AccelerationResult runAcceleration(const VehicleParams& p) {
    FlatGround ground;
    Vehicle car = settledCar(p, ground);
    AccelerationResult r;
    car.inputs.throttle = 1.0;
    double t = 0.0, dist = 0.0, t80 = -1.0;
    while (t < 90.0 && (r.quarterMile < 0.0 || r.t80to120 < 0.0)) {
        car.step(kDt, ground);
        t += kDt;
        const double v = car.forwardSpeed();
        dist += v * kDt;
        const double kmh = v * 3.6;
        if (r.t0to100 < 0.0 && kmh >= 100.0) r.t0to100 = t;
        if (t80 < 0.0 && kmh >= 80.0) t80 = t;
        if (r.t80to120 < 0.0 && kmh >= 120.0) r.t80to120 = t - t80;
        if (r.quarterMile < 0.0 && dist >= 402.336) {
            r.quarterMile = t;
            r.trapSpeed = kmh;
        }
    }
    return r;
}

// ---------------------------------------------------------------- braking
BrakingResult runBraking(const VehicleParams& p, BrakeStyle style, double fromKmh) {
    FlatGround ground;
    Vehicle car = settledCar(p, ground);
    const double v0 = fromKmh / 3.6;
    setRolling(car, v0);
    setNeutral(car);
    for (int i = 0; i < 200; ++i) car.step(kDt, ground); // settle the tires at speed

    BrakingResult r;
    const Vec3 start = car.body.position;
    const Vec3 dir = flat(car.body.toWorldDir({1, 0, 0}));
    const double targetSlip = -0.9 * p.wheelFront.tire.peakSlipRatio;
    double pedal = 0.0, t = 0.0;
    bool foundLimit = false;
    double reactTimer = 0.0;
    while (car.forwardSpeed() > 0.05 && t < 30.0) {
        if (style == BrakeStyle::Stamp) {
            pedal = std::min(1.0, pedal + kDt / 0.1); // ~0.1 s to push the pedal down
        } else {
            // Squeeze until the most-slipping tire reaches just under its peak,
            // ease off if it goes past: what a skilled driver feels for.
            double worst = 0.0;
            // React to the wheel itself slowing below road speed (instant), not to
            // the tire's filtered slip, which lags and makes the foot overshoot.
            for (const auto& w : car.wheels) {
                const double v = std::max(std::abs(w.state.vLong), 0.5);
                worst = std::min(worst, (w.state.omega * w.radius() - w.state.vLong) / v);
            }
            // Find the pressure where a wheel starts to lock, back off to 90 % of
            // it and hold, creeping up slowly as the car (and the load) changes.
            // Reacting harder past the peak only makes the lock-release cycle bigger.
            // React like a person: one back-off, then ~0.1 s before reacting again
            // (the brake pressure needs a moment to follow the foot).
            reactTimer = std::max(0.0, reactTimer - kDt);
            if (worst < targetSlip && reactTimer <= 0.0) {
                pedal *= 0.95;
                foundLimit = true;
                reactTimer = 0.12;
            } else if (worst >= targetSlip) {
                pedal = std::min(1.0, pedal + kDt * (foundLimit ? 0.15 : 2.0)); // squeeze, then creep
            }
        }
        car.inputs.brake = pedal;
        car.step(kDt, ground);
        t += kDt;
        if (car.forwardSpeed() > 3.0) // ABS hands over below walking pace, like real systems
            for (const auto& w : car.wheels) r.wheelsLocked = r.wheelsLocked || w.state.locked;
    }
    const Vec3 moved = car.body.position - start;
    r.distance = dot(moved, dir);
    r.drift = std::abs(dot(moved, flat(cross(dir, Vec3{0, 1, 0}))));
    r.meanDecelG = v0 * v0 / (2.0 * r.distance) / kG;
    return r;
}

// ---------------------------------------------------------------- skidpad
SkidpadResult runSkidpad(const VehicleParams& p, double radius) {
    FlatGround ground;
    Vehicle car = settledCar(p, ground);
    double target = 4.0;
    // Steady-state cornering is driven in one fixed gear (no shifts mid-measurement):
    // 2nd gear covers the skidpad's speed range at ~2500-5000 rpm.
    setCruising(car, target, false, 0.0, 2);

    const Vec3 center{0, 0, -radius}; // circle to the left; the car starts on it heading +X
    const double L = p.wheelbase, rearOffset = p.wheelbase - p.cgToFront;
    const double lookahead = 10.0;

    SkidpadResult r;
    r.radius = radius;
    r.ackermannDeg = std::atan(L / radius) * 180.0 / kPi;

    // Speed up in small steps; each must be held 5 s while staying on the line.
    double lineIntegral = 0.0;
    for (int stage = 0; stage < 200; ++stage) {
        const int hold = 5000, judge = 2000;
        double worstErr = 0.0, latSum = 0.0, steerSum = 0.0, speedSum = 0.0, betaSum = 0.0, fSum = 0.0, rSum = 0.0;
        bool spun = false, saturated = false;
        for (int i = 0; i < hold; ++i) {
            // Pure pursuit from the rear axle to a point `lookahead` ahead on the circle.
            const Vec3 rear = car.body.toWorld({-rearOffset, 0, 0});
            const Vec3 rel = rear - center;
            const double theta = std::atan2(rel.z, rel.x) - lookahead / radius;
            const Vec3 aim = center + Vec3{radius * std::cos(theta), 0, radius * std::sin(theta)};
            const Vec3 fwd = flat(car.body.toWorldDir({1, 0, 0}));
            const Vec3 left = flat(car.body.toWorldDir({0, 0, -1}));
            const Vec3 d = aim - rear;
            const double alpha = std::atan2(dot(d, left), dot(d, fwd));
            const double ld = std::sqrt(d.x * d.x + d.z * d.z);
            // Plus a correction for sitting wide of the line (integral of the radius
            // error): pure pursuit alone only steers more once the car has already
            // drifted, so an understeering car settles wide before its tires peak.
            const Vec3 cg = car.body.position - center;
            const double radiusErr = std::sqrt(cg.x * cg.x + cg.z * cg.z) - radius; // + = wide
            lineIntegral = std::clamp(lineIntegral + radiusErr * kDt, -2.0, 2.0);
            const double steer = std::atan(2.0 * L * std::sin(alpha) / ld) + 0.02 * radiusErr + 0.02 * lineIntegral;
            car.inputs.steer = std::clamp(steer / p.maxSteerAngle, -1.0, 1.0);
            holdSpeed(car, target);
            car.step(kDt, ground);

            const Vec3 vel = car.body.linearVelocity;
            const double sideslip = std::atan2(dot(vel, left), std::max(1e-3, dot(vel, fwd)));
            if (std::abs(sideslip) > 15.0 * kPi / 180.0) spun = true;
            if (i >= hold - judge) {
                const Vec3 c = car.body.position - center;
                worstErr = std::max(worstErr, std::abs(std::sqrt(c.x * c.x + c.z * c.z) - radius));
                latSum += car.forwardSpeed() * car.body.angularVelocity.y;
                steerSum += 0.5 * (car.wheels[FL].state.steerAngle + car.wheels[FR].state.steerAngle);
                speedSum += car.forwardSpeed();
                betaSum += sideslip;
                fSum += 0.5 * (car.wheels[FL].state.slipAngle + car.wheels[FR].state.slipAngle);
                rSum += 0.5 * (car.wheels[RL].state.slipAngle + car.wheels[RR].state.slipAngle);
                saturated = saturated || std::abs(car.inputs.steer) >= 1.0;
            }
        }
        const bool held = !spun && !saturated && worstErr < 1.0 && speedSum / judge > target - 0.3;
        if (!held) {
            r.limitedBy = spun ? "spun" : saturated ? "steering lock" : worstErr >= 1.0 ? "ran wide of the line"
                                                                                          : "could not hold speed";
            char buf[96];
            std::snprintf(buf, sizeof buf, " at %.1f km/h (line error %.2f m)", target * 3.6, worstErr);
            r.limitedBy += buf;
            break;
        }
        r.maxLatG = latSum / judge / kG;
        r.speedKmh = speedSum / judge * 3.6;
        r.steerDeg = steerSum / judge * 180.0 / kPi;
        const double toDeg = 180.0 / kPi / judge;
        r.curve.push_back({r.speedKmh, r.maxLatG, r.steerDeg, betaSum * toDeg, fSum * toDeg, rSum * toDeg});
        target += 0.25;
    }
    // Least-squares slope of (steer - Ackermann) against lateral g, below 0.4 g.
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (const auto& c : r.curve)
        if (c.latG > 0.05 && c.latG < 0.4) {
            const double y = c.steerDeg - r.ackermannDeg;
            n += 1; sx += c.latG; sy += y; sxx += c.latG * c.latG; sxy += c.latG * y;
        }
    if (n >= 3) r.understeerDegPerG = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    return r;
}

// ---------------------------------------------------------------- dyno
DynoResult runDyno(const VehicleParams& p) {
    DynoResult r;
    const Drivetrain dt(p.drivetrain);
    const double redline = p.drivetrain.engine.redlineRpm;
    for (double rpm = 1000.0; rpm <= redline + 1.0; rpm += 250.0) {
        const double T = dt.engineTorqueAt(rpm, 1.0);
        const double kw = T * rpm / kRadPerSecToRpm / 1000.0;
        r.engine.push_back({rpm, T, kw});
        if (T > r.peakTorqueNm) { r.peakTorqueNm = T; r.peakTorqueRpm = rpm; }
        if (kw > r.peakPowerKw) { r.peakPowerKw = kw; r.peakPowerRpm = rpm; }
    }

    // On the road: full throttle in 4th from ~1500 rpm to the limiter; power at the tires.
    FlatGround ground;
    Vehicle car = settledCar(p, ground);
    const auto& gb = p.drivetrain.gearbox;
    const int gear = std::min(4, static_cast<int>(gb.ratios.size()));
    const double G = gb.ratios[static_cast<size_t>(gear - 1)] * p.drivetrain.differential.finalDrive;
    const double v0 = 1500.0 / kRadPerSecToRpm / G * car.wheels[RL].radius();
    setCruising(car, v0, false, 0.0, gear);
    car.inputs.throttle = 1.0;
    for (int i = 0; i < 120000 && car.drivetrain.rpm() < redline - 100.0; ++i) {
        car.step(kDt, ground);
        double power = 0.0;
        for (const auto& w : car.wheels) power += w.state.Fx * w.state.vLong;
        r.peakWheelPowerKw = std::max(r.peakWheelPowerKw, power / 1000.0);
    }
    return r;
}

// ---------------------------------------------------------------- moose test
MooseTrack mooseTrack(double w) {
    // ISO 3888-2:2011 Table 1. Lateral positions: + = right of the entry line.
    // Section 3's lane sits 1 m (the lane offset) beyond section 1's left edge;
    // section 5 shares section 1's right edge. (The offset geometry is read from
    // the standard's Figure 1 layout as commonly reproduced; the table gives only
    // lengths, widths and the 1 m offset.)
    MooseTrack t;
    double x = 0.0;
    for (int i = 0; i < 5; ++i) {
        t.sectionStart[i] = x;
        x += t.sectionLength[i];
    }
    t.total = x;
    const double b1 = 1.1 * w + 0.25, b3 = w + 1.0, b5 = std::max(3.0, 1.3 * w + 0.25);
    t.left[0] = -b1 / 2;
    t.right[0] = b1 / 2;
    t.right[2] = t.left[0] - 1.0;
    t.left[2] = t.right[2] - b3;
    t.right[4] = t.right[0];
    t.left[4] = t.right[4] - b5;
    return t;
}

namespace {
// How the robot test driver attacks the course: how far ahead it looks
// (seconds of travel) and how early it completes each swerve.
struct MooseStyle { double lookTime; double early; };

MooseRun runMooseOnce(const VehicleParams& p, double entryKmh, MooseStyle style) {
    FlatGround ground;
    Vehicle car = settledCar(p, ground);
    const MooseTrack track = mooseTrack(p.bodySize.z);
    const double v0 = entryKmh / 3.6;
    // Highest gear keeping the engine above 2000 rpm; the throttle is released
    // at the start of section 1 and the car coasts through.
    setCruising(car, v0, false, 2000.0);
    const double x0 = car.body.position.x + 40.0; // 40 m straight run-up

    // The line a skilled driver takes: use the lane width, not the lane centres.
    // Enter on the side of lane 1 nearest the dodge, aim for the near edge of
    // lane 3, then for the near edge of lane 5, so each swerve is as small as
    // the cones allow. Swerves cross the open sections 2 and 4.
    const double hw = 0.5 * p.bodySize.z, margin = 0.15;
    const double z1 = track.left[0] + hw + margin;
    const double z3 = track.right[2] - hw - margin;
    const double z5 = track.left[4] + hw + margin;
    auto smooth = [](double u) { u = std::clamp(u, 0.0, 1.0); return 0.5 - 0.5 * std::cos(u * kPi); };
    auto lineAt = [&](double x) {
        const double s2 = track.sectionStart[1], e2 = track.sectionStart[2] - style.early;
        const double s4 = track.sectionStart[3], e4 = track.sectionStart[4] - style.early;
        if (x < s2) return z1;
        if (x < s4) return z1 + (z3 - z1) * smooth((x - s2) / (e2 - s2));
        return z3 + (z5 - z3) * smooth((x - s4) / (e4 - s4));
    };

    const double L = p.wheelbase, rearOffset = p.wheelbase - p.cgToFront;
    const double halfLen = 0.5 * p.bodySize.x, halfWid = 0.5 * p.bodySize.z;
    const double steerRate = 1.0; // rad/s at the road wheels (~860 deg/s at a 15:1 steering wheel)
    MooseRun r;
    for (int i = 0; i < 20000; ++i) {
        const double courseX = car.body.position.x - x0;
        if (courseX > track.total + 5.0) {
            r.passed = true;
            break;
        }
        // Pure pursuit with a speed-dependent look-ahead.
        const Vec3 rear = car.body.toWorld({-rearOffset, 0, 0});
        const double ld = std::clamp(style.lookTime * car.forwardSpeed(), 4.0, 14.0);
        const Vec3 aim{rear.x + ld, 0.0, lineAt(rear.x - x0 + ld)};
        const Vec3 fwd = flat(car.body.toWorldDir({1, 0, 0}));
        const Vec3 left = flat(car.body.toWorldDir({0, 0, -1}));
        Vec3 d = aim - rear;
        d.y = 0.0;
        const double alpha = std::atan2(dot(d, left), dot(d, fwd));
        const double want = std::atan(2.0 * L * std::sin(alpha) / d.length()) / p.maxSteerAngle;
        const double maxStep = steerRate / p.maxSteerAngle * kDt;
        car.inputs.steer = std::clamp(car.inputs.steer + std::clamp(want - car.inputs.steer, -maxStep, maxStep), -1.0, 1.0);
        if (courseX < 0.0) holdSpeed(car, v0);
        else car.inputs.throttle = car.inputs.brake = 0.0;

        car.step(kDt, ground);
        if (courseX < 0.0) continue;

        // Cones: every corner of the car's footprint must stay inside the coned lanes.
        for (int s : {0, 2, 4}) {
            for (double cx : {-halfLen, halfLen})
                for (double cz : {-halfWid, halfWid}) {
                    const Vec3 c = car.body.toWorld({cx, 0, cz});
                    const double x = c.x - x0;
                    if (x >= track.sectionStart[s] && x <= track.sectionStart[s] + track.sectionLength[s] &&
                        (c.z < track.left[s] || c.z > track.right[s])) {
                        r.failure = "hit a cone in section " + std::to_string(s + 1);
                        return r;
                    }
                }
        }
        const Vec3 vel = car.body.linearVelocity;
        const double sideslip = std::abs(std::atan2(dot(vel, left), std::max(1e-3, dot(vel, fwd)))) * 180.0 / kPi;
        r.peakSideslipDeg = std::max(r.peakSideslipDeg, sideslip);
        r.peakLatG = std::max(r.peakLatG, std::abs(car.forwardSpeed() * car.body.angularVelocity.y) / kG);
        r.peakRollDeg = std::max(r.peakRollDeg, std::abs(car.rollAngle()) * 180.0 / kPi);
        if (sideslip > 30.0) {
            r.failure = "spun";
            return r;
        }
    }
    if (!r.passed && r.failure.empty()) r.failure = "did not finish";
    return r;
}
} // namespace

MooseRun runMooseAt(const VehicleParams& p, double entryKmh) {
    // Like a real test driver, a few attempts per speed with different timing;
    // the speed passes if any attempt is clean. This keeps the result about the
    // car, not about one fixed driving style.
    MooseRun firstFail;
    for (double look : {0.35, 0.5, 0.7})
        for (double early : {0.0, 3.0, 6.0}) {
            const MooseRun run = runMooseOnce(p, entryKmh, {look, early});
            if (run.passed) return run;
            if (firstFail.failure.empty()) firstFail = run;
        }
    return firstFail;
}

MooseResult runMooseTest(const VehicleParams& p) {
    MooseResult r;
    for (double kmh = 50.0; kmh <= 130.0; kmh += 2.0) {
        const MooseRun run = runMooseAt(p, kmh);
        if (!run.passed) {
            r.firstFailKmh = kmh;
            r.failure = run.failure;
            break;
        }
        r.maxPassKmh = kmh;
        r.atMax = run;
    }
    return r;
}

Report runAll(const VehicleParams& car) {
    Report r;
    r.carName = car.name;
    r.accel = runAcceleration(car);
    r.brakeStamp = runBraking(car, BrakeStyle::Stamp);
    r.brakeThreshold = runBraking(car, BrakeStyle::Threshold);
    r.skidpad = runSkidpad(car);
    r.dyno = runDyno(car);
    r.moose = runMooseTest(car);
    return r;
}

} // namespace drive::proving
