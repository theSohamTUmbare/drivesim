#pragma once
#include "Ground.h"
#include "RigidBody.h"

namespace drive {

struct SuspensionParams {
    Vec3 mountLocal;              // top mount, body frame (relative to CoM)
    double restLength = 0.35;     // m, fully extended spring length
    double wheelRadius = 0.32;    // m
    double springRate = 31000.0;  // N/m  (wheel rate)
    double damperBump = 1500.0;   // N·s/m, compression
    double damperRebound = 2500.0;// N·s/m, extension
    double maxCompression = 0.20; // m, bump stop engages beyond this
    double bumpStopRate = 250000.0; // N/m
};

struct SuspensionState {
    bool contact = false;
    double length = 0.0;          // current spring length (m)
    double compression = 0.0;     // rest - length (m)
    double compressionRate = 0.0; // m/s, + = compressing
    double force = 0.0;           // N spring + damper force along the suspension axis
    double normalLoad = 0.0;      // N the road pushes back along its normal (tire Fz)
    Vec3 mountWorld;
    Vec3 wheelCenterWorld;
    Vec3 contactPoint;
    Vec3 contactNormal{0, 1, 0};
};

// Raycast spring/damper corner. The wheel itself has no mass yet (unsprung
// mass and tire forces are the next modules).
class Suspension {
public:
    Suspension() = default;
    explicit Suspension(const SuspensionParams& p) : params(p) {}

    void update(RigidBody& body, const Ground& ground, double dt);

    SuspensionParams params;
    SuspensionState state;
};

} // namespace drive
