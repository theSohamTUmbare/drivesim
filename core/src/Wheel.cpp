#include "drive/Wheel.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace drive {

Wheel::Wheel(const SuspensionParams& sp, const WheelParams& wp)
    : suspension(sp), params(wp), m_tire(wp.tire) {}

void Wheel::reset() {
    suspension.reset();
    const double steer = state.steerAngle;
    state = {};
    state.steerAngle = steer;
}

double Wheel::unsprungMass() const { return suspension.params.unsprungMass + params.mass; }

void Wheel::updateForces(RigidBody& body, const Ground& ground, double dt, const Vec3& gravity) {
    UnsprungInputs in;
    in.mass = unsprungMass();
    in.tireStiffness = params.tire.verticalStiffness;
    in.tireDamping = params.tire.verticalDamping;
    in.gravity = gravity;
    suspension.update(body, ground, dt, in);
    updateTire(body, dt);
}

void Wheel::finishSpin(double dt) {
    // The solver stops a held wheel to within rounding (~1e-17 rad/s), never
    // bit-exactly, so "locked" means held by the brake below a tiny threshold.
    state.locked = state.brakeTorque > 0.0 && std::abs(state.omega) < 1e-6;
    if (state.locked) state.omega = 0.0;
    state.spinAngle = std::fmod(state.spinAngle + state.omega * dt, 2.0 * std::numbers::pi);
}

void Wheel::updateTire(RigidBody& body, double dt) {
    const SuspensionState& ss = suspension.state;
    const TireParams& tp = params.tire;

    // Wheel heading in the body frame: rotate +X about +Y by the steer angle
    // (+steer turns the nose left, toward -Z).
    // Bushing compliance: last step's cornering force (Fy, + = left) steers the wheel
    // slightly. Fronts give way (steer less into the turn), rears follow the force:
    // both make the car understeer, as on real cars.
    const bool frontWheel = suspension.params.mountLocal.x > 0.0;
    state.complianceSteer = (frontWheel ? -1.0 : 1.0) * suspension.params.complianceSteer * state.Fy;
    const double steer = state.steerAngle + state.complianceSteer;
    const double c = std::cos(steer), s = std::sin(steer);
    const Vec3 headingBody{c, 0.0, -s};

    // Camber relative to the body: static + gain with compression. "Top out"
    // leans toward the car's left for a left wheel and its right for a right wheel.
    const SuspensionParams& sp = suspension.params;
    const double side = sp.mountLocal.z < 0.0 ? 1.0 : -1.0; // +1 = left wheel
    const double camberBody = sp.staticCamber + sp.camberGain * (ss.compression - sp.rideCompression);
    const double leanBody = side * camberBody; // toward the body's left
    const Vec3 upB = body.toWorldDir({0, 1, 0});
    const Vec3 leftB = body.toWorldDir({0, 0, -1});
    wheelUpWorld = upB * std::cos(leanBody) + leftB * std::sin(leanBody);

    if (!ss.contact) {
        // In the air: no load, rubber springs back, nothing to push on.
        headingWorld = body.toWorldDir(headingBody);
        rightWorld = cross(headingWorld, upB);
        state.Fz = state.Fx = state.Fy = state.usage = state.Mz = 0.0;
        state.deflLong = state.deflLat = 0.0;
        state.slipRatio = state.slipAngle = 0.0;
        state.vLong = state.vLat = 0.0;
        state.camber = camberBody;
        suspension.state.linkForce = 0.0;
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

    // --- Camber relative to the road -----------------------------------------
    // Body roll adds to the suspension's own camber: in a corner the outside
    // wheel leans out with the body and loses some of its negative camber.
    const double leanLeft = std::asin(std::clamp(dot(wheelUpWorld, -right), -1.0, 1.0));
    state.camber = side * leanLeft;

    // --- Forces ---------------------------------------------------------------
    state.Fz = ss.normalLoad;
    const SurfaceProps& surface = surfaceProps(ss.surface);
    state.rollingResistance = tp.rollingResistance + surface.extraRollingResistance;
    const TireForce f = m_tire.forces(state.slipRatio, tanAlpha, state.Fz, leanLeft, surface.grip);
    state.Fx = f.Fx;
    state.Fy = f.Fy;
    state.usage = f.usage;

    // Forces act at the road. Fy is "+ = left" and `right` points right.
    const Vec3 lateral = right * (-f.Fy);
    const Vec3 force = fwd * f.Fx + lateral;
    body.applyForceAtPoint(force, ss.contactPoint);

    // Self-aligning torque: Fy acts `trail` behind the contact centre.
    const Vec3 aligning = cross(fwd * (-f.trail), lateral);
    body.applyTorque(aligning);
    state.Mz = f.trail * f.Fy; // + = turning the wheel back toward its travel

    // Roll centre: the linkage carries the sideways force from the patch toward
    // the roll centre (car centreline, rollCenterHeight up), so part of the
    // weight transfer bypasses the springs as a vertical "jacking" force.
    // Used by the suspension next step (one step of lag at 1 kHz).
    const double sideForce = dot(force, body.toWorldDir({0, 0, 1})); // + = toward the car's right
    const double z = sp.mountLocal.z;
    suspension.state.linkForce = std::abs(z) > 0.01 ? -sideForce * sp.rollCenterHeight / z : 0.0;
}

} // namespace drive
