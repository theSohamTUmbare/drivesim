#include "drive/Suspension.h"

#include <algorithm>

namespace drive {

void Suspension::update(RigidBody& body, const Ground& ground, double /*dt*/) {
    const Vec3 mount = body.toWorld(params.mountLocal);
    const Vec3 down = body.toWorldDir({0, -1, 0});
    state.mountWorld = mount;

    RayHit hit;
    const double maxDist = params.restLength + params.wheelRadius;
    if (!ground.raycast(mount, down, maxDist, hit)) {
        state.contact = false;
        state.length = params.restLength;
        state.compression = 0.0;
        state.compressionRate = 0.0;
        state.force = 0.0;
        state.normalLoad = 0.0;
        state.wheelCenterWorld = mount + down * params.restLength;
        return;
    }

    state.contact = true;
    state.length = hit.distance - params.wheelRadius;
    state.compression = params.restLength - state.length;
    // Ground is static, so compression speed is the mount's velocity along the axis.
    state.compressionRate = dot(body.pointVelocity(mount), down);

    const double damping = state.compressionRate > 0.0 ? params.damperBump : params.damperRebound;
    double f = params.springRate * state.compression + damping * state.compressionRate;
    if (state.compression > params.maxCompression)
        f += params.bumpStopRate * (state.compression - params.maxCompression);
    f = std::max(f, 0.0); // a spring sitting on the ground can push, never pull

    state.contactPoint = hit.point;
    state.contactNormal = hit.normal;
    state.wheelCenterWorld = mount + down * state.length;

    // The road can only push along its own normal (friction is the tire's job).
    // The spring sets how hard it pushes: the normal force whose component along
    // the suspension axis equals the spring force. The rest is carried by the
    // suspension links. Pushing along the tilted strut axis instead would invent
    // a horizontal force whenever the body pitches or rolls (a classic raycast-
    // vehicle bug: ~5 % phantom braking under acceleration).
    const double cosTilt = std::max(dot(hit.normal, -down), 0.2);
    state.force = f;
    state.normalLoad = f / cosTilt;

    body.applyForceAtPoint(hit.normal * state.normalLoad, hit.point);
}

} // namespace drive
