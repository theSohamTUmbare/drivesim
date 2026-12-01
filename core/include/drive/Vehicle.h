#pragma once
#include <array>
#include <string>

#include "Drivetrain.h"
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
    int shiftRequest = 0;   // +1 up / -1 down this step (consumed by step())
};

// Everything that defines a car. Filled from part files by the loader
// (loader/), or from these defaults: the reference test sedan.
struct VehicleParams {
    std::string name = "Reference sedan";

    // Chassis
    double mass = 1400.0;              // kg, the whole car (includes the unsprung wheel masses)
    Vec3 bodySize{4.5, 1.4, 1.8};      // L x H x W, used for inertia + drawing
    Vec3 inertia{};                    // principal moments; zero => solid-box estimate
    double wheelbase = 2.70;           // m
    double trackFront = 1.56;          // m
    double trackRear = 1.56;           // m
    double cgToFront = 1.35;           // m, CoM to front axle (wheelbase - this = to rear)
    // Suspension top mount Y relative to CoM. +0.05 puts the CoM ~0.51 m above the
    // road at rest: a typical sedan (static stability t/2h ~ 1.5, so it slides
    // long before it could tip). Lower this and you get an SUV that can roll.
    double mountHeight = 0.05;

    // Corners
    SuspensionParams front = defaultFrontSuspension();
    SuspensionParams rear = defaultRearSuspension();
    WheelParams wheelFront{};
    WheelParams wheelRear{};

    // Steering
    double maxSteerAngle = 0.55;       // rad at the road wheel (~31 degrees)
    double ackermann = 1.0;            // 0 = parallel steer, 1 = full Ackermann

    // Brakes (N·m per wheel at full pedal)
    double brakeTorqueFront = 3000.0;
    double brakeTorqueRear = 1800.0;
    double handbrakeTorque = 2500.0;   // rear wheels

    // Anti-lock brakes: per wheel, release pressure the moment the wheel slips
    // past absTargetSlip, rebuild it when the wheel recovers. Off = a bare
    // hydraulic system where a hard stop locks the wheels.
    bool abs = false;
    double absTargetSlip = 0.10;       // braking slip ratio the ABS aims to stay under
    double absMinSpeed = 1.5;          // m/s; below this ABS lets the wheels stop

    // Engine -> clutch -> gearbox -> differential
    DrivetrainParams drivetrain = defaultDrivetrain();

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

    // Body roll relative to the road, rad (+ = leaning to the right).
    double rollAngle() const;

    RigidBody body;
    std::array<Wheel, 4> wheels;
    Drivetrain drivetrain;
    VehicleInputs inputs;

    // ABS: share of the pedal's pressure each wheel is getting (1 = all of it).
    std::array<double, 4> absPressure{1.0, 1.0, 1.0, 1.0};
    bool absActive = false; // modulating this step

private:
    void applySteering();
    void applyBrakes(double dt);
    void applyAntiRollBars();

    VehicleParams m_params;
};

} // namespace drive
