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

    state.force = f;
    state.contactPoint = hit.point;
    state.contactNormal = hit.normal;
    state.wheelCenterWorld = mount + down * state.length;

    body.applyForceAtPoint(-down * f, mount);
}

} // namespace drive
