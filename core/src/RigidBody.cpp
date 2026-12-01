#include "drive/RigidBody.h"

namespace drive {

RigidBody::RigidBody(double mass, const Vec3& principalInertia) {
    setMass(mass);
    setInertia(principalInertia);
}

void RigidBody::setMass(double mass) {
    m_mass = mass;
    m_invMass = mass > 0.0 ? 1.0 / mass : 0.0;
}

void RigidBody::setInertia(const Vec3& I) {
    m_inertia = I;
    m_invInertia = {I.x > 0 ? 1.0 / I.x : 0.0, I.y > 0 ? 1.0 / I.y : 0.0, I.z > 0 ? 1.0 / I.z : 0.0};
}

void RigidBody::applyForce(const Vec3& f) { m_force += f; }

void RigidBody::applyForceAtPoint(const Vec3& f, const Vec3& p) {
    m_force += f;
    m_torque += cross(p - position, f);
}

void RigidBody::applyTorque(const Vec3& t) { m_torque += t; }

void RigidBody::applyImpulseAtPoint(const Vec3& j, const Vec3& p) {
    linearVelocity += j * m_invMass;
    angularVelocity += inverseInertiaWorld() * cross(p - position, j);
}

Vec3 RigidBody::pointVelocity(const Vec3& p) const {
    return linearVelocity + cross(angularVelocity, p - position);
}

Mat3 RigidBody::inverseInertiaWorld() const {
    const Mat3 R = Mat3::fromQuat(orientation);
    return R * Mat3::diagonal(m_invInertia) * R.transposed();
}

Vec3 RigidBody::angularMomentum() const {
    // L = R * Ib * R^T * w
    const Vec3 wBody = orientation.inverseRotate(angularVelocity);
    return orientation.rotate(m_inertia.cwiseMul(wBody));
}

double RigidBody::kineticEnergy() const {
    const Vec3 wBody = orientation.inverseRotate(angularVelocity);
    return 0.5 * m_mass * linearVelocity.lengthSq() + 0.5 * dot(wBody, m_inertia.cwiseMul(wBody));
}

void RigidBody::integrate(double dt) {
    // Linear: velocity first, then position with the new velocity (symplectic Euler).
    linearVelocity += m_force * (m_invMass * dt);
    position += linearVelocity * dt;

    // Angular: Euler's equations in the body frame,
    //   I dw/dt = tau - w x (I w)
    const Vec3 wBody = orientation.inverseRotate(angularVelocity);
    const Vec3 tauBody = orientation.inverseRotate(m_torque);
    const Vec3 gyro = cross(wBody, m_inertia.cwiseMul(wBody));
    const Vec3 dwBody = (tauBody - gyro).cwiseMul(m_invInertia) * dt;
    angularVelocity = orientation.rotate(wBody + dwBody);

    orientation = orientation.integrated(angularVelocity, dt);

    clearAccumulators();
}

void RigidBody::clearAccumulators() {
    m_force = {};
    m_torque = {};
}

Vec3 boxInertia(double m, double L, double H, double W) {
    return {
        m / 12.0 * (H * H + W * W), // roll  (about X)
        m / 12.0 * (L * L + W * W), // yaw   (about Y)
        m / 12.0 * (L * L + H * H), // pitch (about Z)
    };
}

} // namespace drive
