#pragma once
#include <array>

#include "Ground.h"
#include "RigidBody.h"
#include "Suspension.h"

namespace drive {

enum WheelIndex : int { FL = 0, FR = 1, RL = 2, RR = 3 };

struct VehicleParams {
    double mass = 1400.0;              // kg, sprung mass for now
    Vec3 bodySize{4.5, 1.4, 1.8};      // L x H x W, used for inertia + drawing
    Vec3 inertia{};                    // principal moments; zero => solid-box estimate
    double wheelbase = 2.70;           // m
    double trackFront = 1.56;          // m
    double trackRear = 1.56;           // m
    double mountHeight = -0.30;        // suspension top mount Y relative to CoM
    double cgToFront = 1.35;           // m, CoM to front axle (wheelbase - this = to rear)
    SuspensionParams front{};
    SuspensionParams rear{};
};

class Vehicle {
public:
    explicit Vehicle(const VehicleParams& p = {});

    void reset(const Vec3& position, const Quat& orientation = {});
    void step(double dt, const Ground& ground, const Vec3& gravity = {0, -9.81, 0});

    const VehicleParams& params() const { return m_params; }

    RigidBody body;
    std::array<Suspension, 4> wheels;

private:
    VehicleParams m_params;
};

} // namespace drive
