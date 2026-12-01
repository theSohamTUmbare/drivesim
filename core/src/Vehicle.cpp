#include "drive/Vehicle.h"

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
        wheels[i] = Suspension(sp);
    }
}

void Vehicle::reset(const Vec3& position, const Quat& orientation) {
    body.position = position;
    body.orientation = orientation;
    body.linearVelocity = {};
    body.angularVelocity = {};
    body.clearAccumulators();
    for (auto& w : wheels) w.state = {};
}

void Vehicle::step(double dt, const Ground& ground, const Vec3& gravity) {
    body.applyForce(gravity * body.mass());
    for (auto& w : wheels) w.update(body, ground, dt);
    body.integrate(dt);
}

} // namespace drive
