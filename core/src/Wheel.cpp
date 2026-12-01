#include "drive/Wheel.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace drive {

Wheel::Wheel(const SuspensionParams& sp, const WheelParams& wp)
    : suspension(sp), params(wp), m_tire(wp.tire) {}

void Wheel::reset() {
    suspension.state = {};
    const double steer = state.steerAngle;
    state = {};
    state.steerAngle = steer;
}

void Wheel::step(RigidBody& body, const Ground& ground, double dt) {
    suspension.update(body, ground, dt);
    updateTire(body, dt);
    integrateSpin(dt);
}

void Wheel::updateTire(RigidBody& body, double dt) {
    const SuspensionState& ss = suspension.state;
    const TireParams& tp = params.tire;

    // Wheel heading in the body frame: rotate +X about +Y by the steer angle
    // (+steer turns the nose left, toward -Z).
    const double c = std::cos(state.steerAngle), s = std::sin(state.steerAngle);
    const Vec3 headingBody{c, 0.0, -s};

    if (!ss.contact) {
        // In the air: no load, rubber springs back, nothing to push on.
        headingWorld = body.toWorldDir(headingBody);
        rightWorld = cross(headingWorld, body.toWorldDir({0, 1, 0}));
        state.Fz = state.Fx = state.Fy = state.usage = 0.0;
        state.deflLong = state.deflLat = 0.0;
        state.slipRatio = state.slipAngle = 0.0;
        state.vLong = state.vLat = 0.0;
        return;
    }

    // Tire frame on the ground: heading projected onto the contact plane.
    const Vec3 n = ss.contactNormal;
    Vec3 fwd = body.toWorldDir(headingBody);
    fwd = (fwd - n * dot(fwd, n)).normalized();
    const Vec3 right = cross(fwd, n);
    headingWorld = fwd;
    rightWorld = right;

    // Hub velocity (the wheel centre moves with the body; the vertical strut
    // motion drops out when projected onto the ground plane).
    const Vec3 vHub = body.pointVelocity(ss.wheelCenterWorld);
    const double vx = dot(vHub, fwd);
    const double vy = dot(vHub, right);
    state.vLong = vx;
    state.vLat = vy;

    const double R = radius();
    const double slideLong = vx - state.omega * R; // patch sliding forward over the road (+ = braking)
    const double absVx = std::abs(vx);

    // --- Contact patch deflection (relaxation-length model) -------------------
    // d(defl)/dt = -slide - |Vx| * defl / sigma
    // Integrated implicitly -> unconditionally stable at any speed.
    // Steady state: defl/sigma = -slide/|Vx| = the classic slip, but it stays
    // finite and well-behaved all the way down to 0 km/h.
    const double prevLong = state.deflLong;
    const double prevLat = state.deflLat;
    state.deflLong = (prevLong - dt * slideLong) / (1.0 + dt * absVx / tp.relaxLengthLong);
    state.deflLat = (prevLat - dt * vy) / (1.0 + dt * absVx / tp.relaxLengthLat);

    // Low speed: the rubber can't stretch beyond its sliding limit (a bristle that
    // slides doesn't keep winding up). Faded out as speed rises.
    const double fade = std::clamp(1.0 - absVx / tp.lowSpeedFade, 0.0, 1.0);
    if (fade > 0.0) {
        const double nx = state.deflLong / tp.relaxLengthLong / tp.peakSlipRatio;
        const double ny = state.deflLat / tp.relaxLengthLat / std::tan(tp.peakSlipAngle);
        const double mag = std::sqrt(nx * nx + ny * ny);
        const double limit = tp.lowSpeedSlipLimit / fade;
        if (mag > limit) {
            const double k = limit / mag;
            state.deflLong *= k;
            state.deflLat *= k;
        }
    }

    // Carcass damping (only matters near standstill; zero in steady state).
    const double rateLong = (state.deflLong - prevLong) / dt;
    const double rateLat = (state.deflLat - prevLat) / dt;
    const double effLong = state.deflLong + tp.lowSpeedDampLong * fade * rateLong;
    const double effLat = state.deflLat + tp.lowSpeedDampLat * fade * rateLat;

    // Lateral deflection is measured to the right; slip angle sign is "force to the left".
    state.slipRatio = effLong / tp.relaxLengthLong;
    const double tanAlpha = -effLat / tp.relaxLengthLat;
    state.slipAngle = std::atan(tanAlpha);

    // --- Forces ---------------------------------------------------------------
    state.Fz = ss.normalLoad;
    const TireForce f = m_tire.forces(state.slipRatio, tanAlpha, state.Fz);
    state.Fx = f.Fx;
    state.Fy = f.Fy;
    state.usage = f.usage;

    // Fy is "+ = left" and `right` points right.
    const Vec3 force = fwd * f.Fx - right * f.Fy;
    body.applyForceAtPoint(force, ss.contactPoint);
}

void Wheel::integrateSpin(double dt) {
    const double R = radius();
    const double I = params.spinInertia;

    // Engine torque spins it up; the road pushes back through the tire.
    state.omega += (state.driveTorque - state.Fx * R) / I * dt;

    // Brakes + rolling resistance: friction torques that oppose spin but can
    // never reverse it. If they can stop the wheel this step, it stops (locks).
    const double resist = state.brakeTorque + params.tire.rollingResistance * state.Fz * R;
    const double maxDelta = resist / I * dt;
    if (std::abs(state.omega) <= maxDelta) {
        state.omega = 0.0;
        state.locked = state.brakeTorque > 0.0;
    } else {
        state.omega -= std::copysign(maxDelta, state.omega);
        state.locked = false;
    }

    state.spinAngle = std::fmod(state.spinAngle + state.omega * dt, 2.0 * std::numbers::pi);
}

} // namespace drive
