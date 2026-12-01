#pragma once
#include "Ground.h"
#include "RigidBody.h"

namespace drive {

struct SuspensionParams {
    Vec3 mountLocal;               // top mount, body frame (relative to CoM)
    double restLength = 0.35;      // m, fully extended (droop stop) mount-to-wheel-centre length
    double wheelRadius = 0.32;     // m, unloaded tire radius
    double springRate = 31000.0;   // N/m  (wheel rate)
    double damperBump = 1500.0;    // N·s/m, compression
    double damperRebound = 2500.0; // N·s/m, extension
    double maxCompression = 0.20;  // m, bump stop engages beyond this
    double bumpStopRate = 250000.0;// N/m

    double unsprungMass = 22.0;    // kg: hub, upright, brake, share of the arms (wheel + tire added separately)
    double antiRollBarRate = 0.0;  // N/m at the wheel, per axle: resists left/right compression difference
    double rollCenterHeight = 0.0; // m above the road: where the linkage carries lateral force into the body
    double staticCamber = 0.0;     // rad at ride height, + = top of the wheel leans outward
    double camberGain = 0.0;       // rad of camber per m of compression from ride height (usually negative)
    // Lateral-force compliance steer: rubber bushings let each wheel steer slightly
    // under its own cornering force. + = the understeer direction (front wheels toe
    // out of the turn, rear wheels steer with it). rad per N at this wheel.
    double complianceSteer = 0.0;

    double rideCompression = 0.0;  // m, compression at static ride height (computed by the vehicle)
};

SuspensionParams defaultFrontSuspension(); // MacPherson-strut-like road car front
SuspensionParams defaultRearSuspension();  // multi-link-like road car rear

struct SuspensionState {
    // Wheel travel: the wheel slides along the strut axis relative to the body.
    double extension = 0.0;       // m, mount to wheel centre (restLength = full droop)
    double extensionRate = 0.0;   // m/s, + = wheel moving away from the body
    double compression = 0.0;     // m, restLength - extension
    double compressionRate = 0.0; // m/s, + = compressing

    double springForce = 0.0;     // N: spring + damper + bump stop
    double arbForce = 0.0;        // N from the anti-roll bar (set by the vehicle each step)
    double linkForce = 0.0;       // N carried by the linkage geometry (roll centre), set by the wheel
    double tireDeflection = 0.0;  // m the tire is squashed
    double normalLoad = 0.0;      // N the road pushes back (tire Fz)

    bool contact = false;
    Vec3 mountWorld;
    Vec3 wheelCenterWorld;
    Vec3 contactPoint;
    Vec3 contactNormal{0, 1, 0};
    Surface surface = Surface::DryAsphalt;

    double prevMountVel = 0.0;    // mount velocity along the strut, last step (for its acceleration)
    bool started = false;
};

struct UnsprungInputs {
    double mass = 42.0;            // kg: suspension unsprung + wheel + tire
    double tireStiffness = 200000; // N/m
    double tireDamping = 150;      // N·s/m
    Vec3 gravity{0, -9.81, 0};
};

// One corner's vertical dynamics: body <-spring/damper/ARB/links-> wheel <-tire-> road.
//
// The body's mass includes the wheels, so it carries their straight-line
// inertia. Each wheel adds one freedom: sliding along the strut. Its equation
// (along the strut direction d, downward):
//     m_u (a_mount·d + x'') = F_spring + F_arb + F_link + Fz (n·d) + m_u (g·d)
// and the body receives the road's normal force at the contact point plus the
// reaction -m_u x'' d at the wheel. Total momentum is exactly conserved, and in
// steady state the road loads sum to the whole car's weight.
class Suspension {
public:
    Suspension() = default;
    explicit Suspension(const SuspensionParams& p) : params(p) { reset(); }

    void reset();
    void update(RigidBody& body, const Ground& ground, double dt, const UnsprungInputs& in);

    SuspensionParams params;
    SuspensionState state;
};

} // namespace drive
