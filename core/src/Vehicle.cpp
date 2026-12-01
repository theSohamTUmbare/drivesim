#include "drive/Vehicle.h"

#include <algorithm>
#include <cmath>

namespace drive {

Vehicle::Vehicle(const VehicleParams& p)
    : drivetrain(p.drivetrain),
      brakes(BrakeParams{p.brakeTorqueFront, p.brakeTorqueRear, p.handbrakeTorque, p.brakeLag, p.abs, p.absTargetSlip}),
      m_params(p) {
    const Vec3 I = (p.inertia.lengthSq() > 0.0)
                       ? p.inertia
                       : boxInertia(p.mass, p.bodySize.x, p.bodySize.y, p.bodySize.z);
    body = RigidBody(p.mass, I);

    const double xf = p.cgToFront;
    const double xr = -(p.wheelbase - p.cgToFront);
    const double h = p.mountHeight;
    // +Z is right, so left wheels sit at -Z.
    const Vec3 mounts[4] = {
        {xf, h, -0.5 * p.trackFront}, // FL
        {xf, h, +0.5 * p.trackFront}, // FR
        {xr, h, -0.5 * p.trackRear},  // RL
        {xr, h, +0.5 * p.trackRear},  // RR
    };
    for (int i = 0; i < 4; ++i) {
        const bool front = i < 2;
        SuspensionParams sp = front ? p.front : p.rear;
        const WheelParams& wp = front ? p.wheelFront : p.wheelRear;
        sp.mountLocal = mounts[i];
        // Static ride height: this corner's share of the weight, minus its own
        // unsprung mass, on its spring. Camber is specified at this height.
        const double axleShare = front ? (p.wheelbase - p.cgToFront) / p.wheelbase : p.cgToFront / p.wheelbase;
        const double cornerLoad = 0.5 * axleShare * p.mass * 9.81;
        sp.rideCompression = std::max(0.0, (cornerLoad - (sp.unsprungMass + wp.mass) * 9.81) / sp.springRate);
        wheels[i] = Wheel(sp, wp);
    }
}

void Vehicle::reset(const Vec3& position, const Quat& orientation) {
    body.position = position;
    body.orientation = orientation;
    body.linearVelocity = {};
    body.angularVelocity = {};
    body.clearAccumulators();
    for (auto& w : wheels) w.reset();
    drivetrain.reset();
    inputs = {};
    brakes.reset();
    absActive = false;
    m_prevForwardSpeed = 0.0;
}

double Vehicle::touchdownHeight() const {
    const auto& sp = wheels[0].suspension.params;
    return -m_params.mountHeight + sp.restLength + sp.wheelRadius;
}

double Vehicle::rollAngle() const {
    // How far the body's up axis tilts toward the car's (level) right side.
    Vec3 right = body.toWorldDir({0, 0, 1});
    right.y = 0.0;
    right = right.normalized();
    return std::asin(std::clamp(dot(body.toWorldDir({0, 1, 0}), right), -1.0, 1.0));
}

void Vehicle::applyAntiRollBars() {
    // A torsion bar across each axle: twisting it (one side compressed more than
    // the other) pushes the more-compressed wheel down and lifts the other.
    const double rates[2] = {m_params.front.antiRollBarRate, m_params.rear.antiRollBarRate};
    const int pairs[2][2] = {{FL, FR}, {RL, RR}};
    for (int a = 0; a < 2; ++a) {
        auto& left = wheels[static_cast<size_t>(pairs[a][0])].suspension.state;
        auto& right = wheels[static_cast<size_t>(pairs[a][1])].suspension.state;
        const double f = rates[a] * (left.compression - right.compression);
        left.arbForce = f;
        right.arbForce = -f;
    }
}

double Vehicle::forwardSpeed() const {
    return dot(body.linearVelocity, body.toWorldDir({1, 0, 0}));
}

void Vehicle::applySteering() {
    const auto& p = m_params;
    const double center = std::clamp(inputs.steer, -1.0, 1.0) * p.maxSteerAngle;
    double left = center, right = center;

    if (std::abs(center) > 1e-6) {
        // Ackermann: both front wheels aim at the same turn centre, which lies on
        // the rear-axle line at signed distance R (+ = to the left).
        const double L = p.wheelbase;
        const double R = L / std::tan(center);
        const double halfT = 0.5 * p.trackFront;
        const double ackLeft = std::atan(L / (R - halfT));
        const double ackRight = std::atan(L / (R + halfT));
        left = center + p.ackermann * (ackLeft - center);
        right = center + p.ackermann * (ackRight - center);
    }
    wheels[FL].state.steerAngle = left;
    wheels[FR].state.steerAngle = right;
    wheels[RL].state.steerAngle = 0.0;
    wheels[RR].state.steerAngle = 0.0;
}

void Vehicle::step(double dt, const Ground& ground, const Vec3& gravity) {
    applySteering();
    // Longitudinal accelerometer (as fitted with stability control): last step's change in speed.
    const double fwdSpeed = forwardSpeed();
    const double longAccel = (fwdSpeed - m_prevForwardSpeed) / dt;
    m_prevForwardSpeed = fwdSpeed;
    brakes.update(dt, inputs.brake, inputs.handbrake, longAccel, wheels);
    absActive = brakes.absActive();

    body.applyForce(gravity * body.mass());
    const Vec3 v = body.linearVelocity;
    body.applyForce(v * (-0.5 * m_params.airDensity * m_params.dragArea * v.length()));

    // 1. Suspension + tire forces on the body (uses current wheel spin).
    applyAntiRollBars();
    for (auto& w : wheels) w.updateForces(body, ground, dt, gravity);

    // 2. All rotating parts together: engine, clutch, gears, diff, brakes, wheels.
    if (inputs.shiftRequest != 0) {
        drivetrain.requestShift(inputs.shiftRequest);
        inputs.shiftRequest = 0;
    }
    drivetrain.step(dt, wheels, inputs.throttle, forwardSpeed());
    for (auto& w : wheels) w.finishSpin(dt);

    // 3. Move the body.
    body.integrate(dt);
}

} // namespace drive
