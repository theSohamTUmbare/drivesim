#pragma once
#include "Ground.h"
#include "RigidBody.h"
#include "Suspension.h"
#include "Tire.h"

namespace drive {

struct WheelParams {
    double spinInertia = 1.1; // kg·m², wheel + tire + brake disc + hub
    double mass = 20.0;       // kg, rim + tire (adds to the suspension's unsprung mass)
    TireParams tire{};
};

struct WheelState {
    // Spin
    double omega = 0.0;      // rad/s, + = rolling forward
    double spinAngle = 0.0;  // rad, for drawing
    // Inputs for this step (set by the vehicle)
    double steerAngle = 0.0;  // rad, + = left (from the steering)
    double complianceSteer = 0.0; // rad added by bushing compliance (+ = left)
    double driveTorque = 0.0; // N·m delivered by the drivetrain last step (telemetry)
    double brakeTorque = 0.0; // N·m capacity (always opposes spin)
    // Contact patch kinematics, tire frame
    double vLong = 0.0; // m/s along wheel heading
    double vLat = 0.0;  // m/s to the right of the heading
    // Contact patch deflection (the "bent rubber"), metres
    double deflLong = 0.0;
    double deflLat = 0.0;
    // Outputs
    double slipRatio = 0.0; // + = driving
    double slipAngle = 0.0; // rad, + = force pushes left
    double Fz = 0.0;        // N normal load
    double Fx = 0.0;        // N, + = forward
    double Fy = 0.0;        // N, + = left
    double usage = 0.0;     // friction ellipse use 0..1
    double Mz = 0.0;        // N·m self-aligning torque (+ = back toward travel direction)
    double camber = 0.0;    // rad relative to the road, + = top leans outward
    double rollingResistance = 0.0; // Crr now: tire's own + the surface's
    bool locked = false;    // brakes holding the wheel still
};

// One corner: suspension (vertical) + tire (horizontal) + wheel spin.
class Wheel {
public:
    Wheel() = default;
    Wheel(const SuspensionParams& sp, const WheelParams& wp);

    // Suspension first (gives the load), then tire forces on the body.
    // Spin is integrated afterwards by the Drivetrain, which couples every
    // rotating part (engine, clutch, diff, brakes) in one solve.
    void updateForces(RigidBody& body, const Ground& ground, double dt, const Vec3& gravity);
    // After the drivetrain solve: spin angle for drawing, lock flag.
    void finishSpin(double dt);
    void reset();

    double radius() const { return suspension.params.wheelRadius; }
    double unsprungMass() const;
    const TireModel& tire() const { return m_tire; }

    // World-space wheel heading / right (in the road plane) and the wheel's own
    // up direction (leaning with camber), valid after updateForces().
    Vec3 headingWorld;
    Vec3 rightWorld;
    Vec3 wheelUpWorld{0, 1, 0};

    Suspension suspension;
    WheelParams params;
    WheelState state;

private:
    void updateTire(RigidBody& body, double dt);

    TireModel m_tire;
};

} // namespace drive
