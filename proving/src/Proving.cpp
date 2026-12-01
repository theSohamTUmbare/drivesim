#include "drive/proving/Proving.h"

#include <algorithm>
#include <cmath>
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
            if (worst < targetSlip) {
                pedal *= 0.9;
                foundLimit = true;
            } else {
                pedal = std::min(1.0, pedal + kDt * (foundLimit ? 0.15 : 2.0));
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
    double target = 8.0;
    setCruising(car, target, true);

    const Vec3 center{0, 0, -radius}; // circle to the left; the car starts on it heading +X
    const double L = p.wheelbase, rearOffset = p.wheelbase - p.cgToFront;
    const double lookahead = 10.0;

    SkidpadResult r;
    r.radius = radius;
    r.ackermannDeg = std::atan(L / radius) * 180.0 / kPi;

    // Speed up in small steps; each must be held 5 s while staying on the line.
    for (int stage = 0; stage < 200; ++stage) {
        const int hold = 5000, judge = 2000;
        double worstErr = 0.0, latSum = 0.0, steerSum = 0.0, speedSum = 0.0;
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
            const double steer = std::atan(2.0 * L * std::sin(alpha) / ld);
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
                saturated = saturated || std::abs(car.inputs.steer) >= 1.0;
            }
        }
        const bool held = !spun && !saturated && worstErr < 1.0 && speedSum / judge > target - 0.3;
        if (!held) break;
        r.maxLatG = latSum / judge / kG;
        r.speedKmh = speedSum / judge * 3.6;
        r.steerDeg = steerSum / judge * 180.0 / kPi;
        target += 0.25;
    }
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

Report runAll(const VehicleParams& car) {
    Report r;
    r.carName = car.name;
    r.accel = runAcceleration(car);
    r.brakeStamp = runBraking(car, BrakeStyle::Stamp);
    r.brakeThreshold = runBraking(car, BrakeStyle::Threshold);
    r.skidpad = runSkidpad(car);
    r.dyno = runDyno(car);
    return r;
}

} // namespace drive::proving
