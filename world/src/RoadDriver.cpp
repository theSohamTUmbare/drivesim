#include "drive/world/RoadDriver.h"

#include <algorithm>
#include <cmath>

namespace drive::world {

void RoadDriver::drive(const Vehicle& car, const RoadWorld& w, double& throttle, double& brake, double& steer) {
    const auto& cl = w.centerline;
    if (cl.size() < 50) return;
    const Vec3 pos = car.body.position;

    // Nearest centreline point, searched near the last one.
    size_t best = index;
    double bestD = 1e18;
    const size_t lo = index > 10 ? index - 10 : 0, hi = std::min(cl.size() - 2, index + 60);
    for (size_t k = lo; k <= hi; ++k) {
        const double dx = cl[k].x - pos.x, dz = cl[k].z - pos.z;
        if (dx * dx + dz * dz < bestD) {
            bestD = dx * dx + dz * dz;
            best = k;
        }
    }
    index = best;
    auto rightAt = [&](size_t k) {
        Vec3 dir = cl[k + 1] - cl[k];
        dir.y = 0.0;
        dir = dir.normalized();
        return Vec3{-dir.z, 0.0, dir.x};
    };
    const double lane = 0.5 * w.roadHalfWidth;
    crossTrack = dot(pos - cl[index], rightAt(index)) - lane;

    // Steering: pure pursuit to a point on the right-hand lane, further ahead at speed.
    const double v = car.forwardSpeed();
    const size_t aimK = std::min(cl.size() - 2, index + static_cast<size_t>(std::clamp(0.7 * v, 6.0, 25.0)));
    const Vec3 aim = cl[aimK] + rightAt(aimK) * lane;
    const auto& p = car.params();
    const Vec3 rear = car.body.toWorld({-(p.wheelbase - p.cgToFront), 0, 0});
    Vec3 fwd = car.body.toWorldDir({1, 0, 0}), left = car.body.toWorldDir({0, 0, -1});
    fwd.y = left.y = 0.0;
    fwd = fwd.normalized();
    left = left.normalized();
    Vec3 d = aim - rear;
    d.y = 0.0;
    const double alpha = std::atan2(dot(d, left), dot(d, fwd));
    steer = std::clamp(std::atan(2.0 * p.wheelbase * std::sin(alpha) / d.length()) / p.maxSteerAngle, -1.0, 1.0);

    // Speed: the tightest radius in the next ~80 m sets a comfortable corner speed.
    double radius = 1e9;
    for (size_t k = index; k + 40 < cl.size() && k < index + 80; k += 10) {
        const Vec3 a = cl[k], b = cl[k + 20], c = cl[k + 40];
        const double ab = std::hypot(b.x - a.x, b.z - a.z), bc = std::hypot(c.x - b.x, c.z - b.z),
                     ca = std::hypot(a.x - c.x, a.z - c.z);
        const double area2 = std::abs((b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x));
        if (area2 > 1e-6) radius = std::min(radius, ab * bc * ca / (2.0 * area2));
    }
    cornerRadius = radius;
    const double grip = surfaceProps(w.ground->weathered(Surface::DryAsphalt)).grip;
    targetSpeed = std::min(80.0 / 3.6, std::sqrt(0.45 * grip * 9.81 * radius));
    const double err = targetSpeed - v;
    throttle = std::clamp(0.5 * err + 0.2, 0.0, 1.0);
    // Feel for wheelspin, like a skilled driver: ease off when a driven wheel
    // turns faster than the road by more than about the tire's peak slip (12 %):
    // spinning past the peak loses forward grip and sideways grip with it.
    double spin = 0.0;
    for (int i : {car.drivetrain.drivenLeft(), car.drivetrain.drivenRight()}) {
        const auto& s = car.wheels[static_cast<size_t>(i)].state;
        if (std::abs(s.vLong) > 0.5) spin = std::max(spin, (s.omega * car.wheels[static_cast<size_t>(i)].radius() - s.vLong) / std::abs(s.vLong));
    }
    if (spin > 0.08) throttle = std::min(throttle, std::max(0.0, 1.0 - (spin - 0.08) / 0.06));
    // And feel the rear going light: the driven tires share one grip budget between
    // pushing and turning (the friction ellipse). Past ~85 % of it, ease off so
    // there is grip left for the corner -- what skilled drivers and traction control do.
    double usage = 0.0;
    for (int i : {car.drivetrain.drivenLeft(), car.drivetrain.drivenRight()})
        usage = std::max(usage, car.wheels[static_cast<size_t>(i)].state.usage);
    if (usage > 0.85) throttle = std::min(throttle, std::max(0.0, (0.95 - usage) / 0.10));
    brake = err < -1.0 ? std::clamp(-0.25 * err, 0.0, 0.6) : 0.0;
    // Feel for lock: ease the brake when any wheel turns >6 % slower than the road.
    double lock = 0.0;
    for (size_t i = 0; i < 4; ++i) {
        const auto& s = car.wheels[i].state;
        if (std::abs(s.vLong) > 1.0) lock = std::max(lock, (s.vLong - s.omega * car.wheels[i].radius()) / std::abs(s.vLong));
    }
    if (lock > 0.06) brake *= std::clamp(1.0 - (lock - 0.06) / 0.06, 0.0, 1.0);
    if (finished(w)) {
        throttle = 0.0;
        brake = 0.5;
    }
}

} // namespace drive::world
