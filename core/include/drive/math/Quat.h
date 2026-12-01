#pragma once
#include "Vec3.h"

namespace drive {

// Unit quaternion representing a rotation (body -> world).
struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static Quat fromAxisAngle(const Vec3& axis, double radians) {
        const Vec3 a = axis.normalized();
        const double h = 0.5 * radians;
        const double s = std::sin(h);
        return {std::cos(h), a.x * s, a.y * s, a.z * s};
    }

    constexpr Quat operator*(const Quat& o) const {
        return {
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w,
        };
    }

    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }

    Quat normalized() const {
        const double l = std::sqrt(w * w + x * x + y * y + z * z);
        return l > 0.0 ? Quat{w / l, x / l, y / l, z / l} : Quat{};
    }

    // Rotate a vector: v' = q v q*  (optimised form).
    constexpr Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = 2.0 * cross(u, v);
        return v + w * t + cross(u, t);
    }

    constexpr Vec3 inverseRotate(const Vec3& v) const { return conjugate().rotate(v); }

    // First-order integration with world-space angular velocity:
    // dq/dt = 0.5 * (0, omega) * q
    Quat integrated(const Vec3& omegaWorld, double dt) const {
        const Quat wq{0.0, omegaWorld.x, omegaWorld.y, omegaWorld.z};
        const Quat dq = wq * (*this);
        const double h = 0.5 * dt;
        return Quat{w + dq.w * h, x + dq.x * h, y + dq.y * h, z + dq.z * h}.normalized();
    }
};

} // namespace drive
