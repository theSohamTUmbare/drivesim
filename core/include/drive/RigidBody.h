#pragma once
#include "math/Mat3.h"

namespace drive {

// Coordinate convention (right-handed, SI units):
//   +X forward, +Y up, +Z right.   Metres, kilograms, seconds, newtons, radians.
// `position` is the centre of mass. Angular velocity is stored in world space.
class RigidBody {
public:
    RigidBody() = default;
    RigidBody(double mass, const Vec3& principalInertia);

    void setMass(double mass);
    void setInertia(const Vec3& principalInertia); // body-frame principal moments (kg·m²)

    double mass() const { return m_mass; }
    double invMass() const { return m_invMass; }
    const Vec3& inertiaBody() const { return m_inertia; }

    // --- Forces (accumulated, cleared after integrate) ---
    void applyForce(const Vec3& forceWorld);
    void applyForceAtPoint(const Vec3& forceWorld, const Vec3& pointWorld);
    void applyTorque(const Vec3& torqueWorld);
    void applyImpulseAtPoint(const Vec3& impulseWorld, const Vec3& pointWorld);

    // --- Kinematics helpers ---
    Vec3 toWorld(const Vec3& localPoint) const { return position + orientation.rotate(localPoint); }
    Vec3 toWorldDir(const Vec3& localDir) const { return orientation.rotate(localDir); }
    Vec3 toLocalDir(const Vec3& worldDir) const { return orientation.inverseRotate(worldDir); }
    Vec3 pointVelocity(const Vec3& pointWorld) const;

    Mat3 inverseInertiaWorld() const;
    Vec3 angularMomentum() const;
    double kineticEnergy() const;

    // Semi-implicit (symplectic) Euler step, including the gyroscopic term.
    void integrate(double dt);
    void clearAccumulators();

    // --- State ---
    Vec3 position;
    Quat orientation;
    Vec3 linearVelocity;
    Vec3 angularVelocity; // world space, rad/s

    const Vec3& accumulatedForce() const { return m_force; }
    const Vec3& accumulatedTorque() const { return m_torque; }

private:
    double m_mass = 1.0;
    double m_invMass = 1.0;
    Vec3 m_inertia{1, 1, 1};
    Vec3 m_invInertia{1, 1, 1};
    Vec3 m_force;
    Vec3 m_torque;
};

// Principal inertia of a solid box with dimensions along X (length), Y (height), Z (width).
Vec3 boxInertia(double mass, double length, double height, double width);

} // namespace drive
