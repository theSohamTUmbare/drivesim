#include "drive/Suspension.h"

#include <algorithm>
#include <numbers>

namespace drive {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
}

SuspensionParams defaultFrontSuspension() {
    SuspensionParams p;
    p.antiRollBarRate = 12000.0;
    p.rollCenterHeight = 0.06;
    p.staticCamber = -1.0 * kDeg;
    p.camberGain = -10.0 * kDeg; // per metre of compression
    p.complianceSteer = 0.25 * kDeg / 1000.0; // ~0.12 deg per kN of axle force
    return p;
}

SuspensionParams defaultRearSuspension() {
    SuspensionParams p;
    p.antiRollBarRate = 4000.0;
    p.rollCenterHeight = 0.12;
    p.staticCamber = -1.5 * kDeg;
    p.camberGain = -20.0 * kDeg;
    p.complianceSteer = 0.20 * kDeg / 1000.0; // ~0.10 deg per kN of axle force
    return p;
}

void Suspension::reset() {
    state = {};
    state.extension = params.restLength;
}

void Suspension::update(RigidBody& body, const Ground& ground, double dt, const UnsprungInputs& in) {
    const Vec3 mount = body.toWorld(params.mountLocal);
    const Vec3 d = body.toWorldDir({0, -1, 0}); // strut direction, toward the road
    state.mountWorld = mount;

    // Mount acceleration along the strut (from last step's velocity).
    const double mountVel = dot(body.pointVelocity(mount), d);
    const double mountAcc = state.started ? (mountVel - state.prevMountVel) / dt : 0.0;
    state.prevMountVel = mountVel;
    state.started = true;

    const double x = state.extension;
    const double xd = state.extensionRate;
    const Vec3 center = mount + d * x;
    const Vec3 centerVel = body.pointVelocity(center) + d * xd;
    const double R = params.wheelRadius;

    // ---- tire: a stiff spring between the wheel and the road
    RayHit hit;
    double Fz = 0.0;
    Vec3 n{0, 1, 0};
    state.contact = false;
    state.tireDeflection = 0.0;
    if (ground.raycast(mount, d, params.restLength + R, hit)) {
        n = hit.normal;
        state.surface = hit.surface;
        const double height = dot(center - hit.point, n); // wheel centre above the road
        const double defl = R - height;
        if (defl > 0.0) {
            const double deflRate = -dot(centerVel, n);
            Fz = std::max(0.0, in.tireStiffness * defl + in.tireDamping * deflRate);
            state.contact = true;
            state.tireDeflection = defl;
            state.contactPoint = center - n * height;
        }
    }
    state.contactNormal = n;
    state.normalLoad = Fz;

    // ---- suspension: spring + damper + bump stop (+ ARB and linkage, set by others)
    state.compression = params.restLength - x;
    state.compressionRate = -xd;
    const double damping = state.compressionRate > 0.0 ? params.damperBump : params.damperRebound;
    double Fs = params.springRate * state.compression + damping * state.compressionRate;
    if (state.compression > params.maxCompression)
        Fs += params.bumpStopRate * (state.compression - params.maxCompression);
    state.springForce = Fs;
    const double Fpush = Fs + state.arbForce + state.linkForce; // pushes the wheel away from the body

    // ---- wheel motion along the strut
    const double m = in.mass;
    const double xdd = (Fpush + Fz * dot(n, d) + m * dot(in.gravity, d)) / m - mountAcc;
    double newRate = xd + xdd * dt;
    double newExt = x + newRate * dt;
    if (newExt > params.restLength) { // droop stop: the wheel hangs from the body
        newExt = params.restLength;
        newRate = std::min(newRate, 0.0);
    }
    const double xddActual = (newRate - xd) / dt;
    state.extension = newExt;
    state.extensionRate = newRate;
    state.wheelCenterWorld = mount + d * newExt;

    // ---- forces on the body (whose mass already includes this wheel)
    if (Fz > 0.0) body.applyForceAtPoint(n * Fz, state.contactPoint);
    body.applyForceAtPoint(d * (-m * xddActual), center);
}

} // namespace drive
