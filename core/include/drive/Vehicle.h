#pragma once
#include <array>

#include "Ground.h"
#include "RigidBody.h"
#include "Suspension.h"
#include "Wheel.h"

namespace drive {

enum WheelIndex : int { FL = 0, FR = 1, RL = 2, RR = 3 };

struct VehicleInputs {
    double throttle = 0.0;  // 0..1
    double brake = 0.0;     // 0..1
    double handbrake = 0.0; // 0..1
    double steer = 0.0;     // -1..1, + = left
    bool reverse = false;
};

struct VehicleParams {
    double mass = 1400.0;              // kg, sprung mass for now
    Vec3 bodySize{4.5, 1.4, 1.8};      // L x H x W, used for inertia + drawing
    Vec3 inertia{};                    // principal moments; zero => solid-box estimate
    double wheelbase = 2.70;           // m
    double trackFront = 1.56;          // m
    double trackRear = 1.56;           // m
    // Suspension top mount Y relative to CoM. +0.05 puts the CoM ~0.51 m above the
    // road at rest: a typical sedan (static stability t/2h ~ 1.5, so it slides
    // long before it could tip). Lower this and you get an SUV that can roll.
    double mountHeight = 0.05;
    double cgToFront = 1.35;           // m, CoM to front axle (wheelbase - this = to rear)
    SuspensionParams front{};
    SuspensionParams rear{};
    WheelParams wheel{};

    // Steering
    double maxSteerAngle = 0.55;       // rad at the road wheel (~31 degrees)
    double ackermann = 1.0;            // 0 = parallel steer, 1 = full Ackermann

    // Brakes (N·m per wheel at full pedal)
    double brakeTorqueFront = 3000.0;
    double brakeTorqueRear = 1800.0;
    double handbrakeTorque = 2500.0;   // rear wheels

    // PLACEHOLDER powertrain until the drivetrain module exists:
    // rear-wheel drive, constant power with a wheel-torque cap, open-diff split.
    double maxWheelTorque = 3200.0;    // N·m total at the driven axle
    double maxPower = 110000.0;        // W

    // Aerodynamics: drag = 0.5 * rho * CdA * v^2
    double dragArea = 0.68;            // Cd * frontal area, m²
    double airDensity = 1.225;         // kg/m³
};

class Vehicle {
public:
    explicit Vehicle(const VehicleParams& p = {});

    void reset(const Vec3& position, const Quat& orientation = {});
    void step(double dt, const Ground& ground, const Vec3& gravity = {0, -9.81, 0});

    const VehicleParams& params() const { return m_params; }

    // Speed along the car's heading, m/s (+ forward).
    double forwardSpeed() const;

    // CoM height at which the (level) car's tires just touch flat ground.
    double touchdownHeight() const;

    RigidBody body;
    std::array<Wheel, 4> wheels;
    VehicleInputs inputs;

private:
    void applySteering();
    void applyDriveAndBrakes();

    VehicleParams m_params;
};

} // namespace drive
