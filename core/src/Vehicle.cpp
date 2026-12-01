#include "drive/Vehicle.h"

#include <algorithm>
#include <cmath>

namespace drive {

Vehicle::Vehicle(const VehicleParams& p) : m_params(p) {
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
        SuspensionParams sp = (i < 2) ? p.front : p.rear;
        sp.mountLocal = mounts[i];
        wheels[i] = Wheel(sp, p.wheel);
    }
}

void Vehicle::reset(const Vec3& position, const Quat& orientation) {
    body.position = position;
    body.orientation = orientation;
    body.linearVelocity = {};
    body.angularVelocity = {};
    body.clearAccumulators();
    for (auto& w : wheels) w.reset();
}

double Vehicle::touchdownHeight() const {
    const auto& sp = wheels[0].suspension.params;
    return -m_params.mountHeight + sp.restLength + sp.wheelRadius;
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

void Vehicle::applyDriveAndBrakes() {
    const auto& p = m_params;

    // Placeholder engine: constant power above the torque cap, split 50/50
    // (an open differential delivers equal torque to both sides).
    const double wAvg = 0.5 * (std::abs(wheels[RL].state.omega) + std::abs(wheels[RR].state.omega));
    const double available = std::min(p.maxWheelTorque, p.maxPower / std::max(wAvg, 1e-3));
    const double total = std::clamp(inputs.throttle, 0.0, 1.0) * available * (inputs.reverse ? -1.0 : 1.0);

    const double brake = std::clamp(inputs.brake, 0.0, 1.0);
    const double hand = std::clamp(inputs.handbrake, 0.0, 1.0);

    wheels[FL].state.driveTorque = wheels[FR].state.driveTorque = 0.0;
    wheels[RL].state.driveTorque = wheels[RR].state.driveTorque = 0.5 * total;

    wheels[FL].state.brakeTorque = wheels[FR].state.brakeTorque = brake * p.brakeTorqueFront;
    wheels[RL].state.brakeTorque = wheels[RR].state.brakeTorque =
        brake * p.brakeTorqueRear + hand * p.handbrakeTorque;
}

void Vehicle::step(double dt, const Ground& ground, const Vec3& gravity) {
    applySteering();
    applyDriveAndBrakes();

    body.applyForce(gravity * body.mass());

    const Vec3 v = body.linearVelocity;
    body.applyForce(v * (-0.5 * m_params.airDensity * m_params.dragArea * v.length()));

    for (auto& w : wheels) w.step(body, ground, dt);
    body.integrate(dt);
}

} // namespace drive
