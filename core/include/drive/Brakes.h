#pragma once
#include <array>

#include "Wheel.h"

namespace drive {

struct BrakeParams {
    double torqueFront = 3000.0;    // N·m per wheel at full pressure
    double torqueRear = 1400.0;     // N·m per wheel at full pressure
    double handbrakeTorque = 2500.0; // rear wheels, mechanical (no ABS)
    double hydraulicLag = 0.06;     // s, time constant of pressure following the pedal

    // Anti-lock braking system (+ EBD). Off = a bare hydraulic system.
    bool abs = false;
    double absTargetSlip = 0.10;    // slip the controller aims to stay under
};

// What one ABS channel is doing.
enum class AbsMode { Off, Dump, Hold, Reapply };

struct BrakeChannel {
    double pressure = 0.0;   // 0..1 of full brake torque
    AbsMode mode = AbsMode::Off;
    double prevWheelSpeed = 0.0; // m/s at the tread, last step
    double wheelDecel = 0.0;     // m/s², filtered (+ = slowing)
    double slip = 0.0;           // estimated from the sensors
    double slipLevel = 0.0;      // slip relative to the target (1 = at it), with a low-speed floor
    double lockPressure = 1.0;   // pressure at which this wheel last started to lock (ABS memory)
};

// Brake hydraulics + ABS, built like a real system:
//  - pressure follows the pedal through the hydraulics (first-order lag);
//  - the ABS knows only its sensors: the four wheel speeds and a longitudinal
//    accelerometer (standard with stability control). It estimates the car's
//    speed from the fastest wheel, never letting the estimate fall faster than
//    the accelerometer's deceleration plus a margin;
//  - each channel cycles dump (wheel decelerating too hard / slipping) -> hold
//    (until it spins back up) -> reapply (pressure rebuilt gently);
//  - the rear axle is controlled "select-low": both rears follow the wheel with
//    less grip, so split grip (one side on ice) doesn't yank the car sideways;
//  - yaw-moment build-up delay: on the front axle the grippier side's pressure may
//    only rise gradually above the other side's, so braking with one side on ice
//    doesn't twist the car faster than a driver can counter-steer;
//  - EBD: without ABS intervening, rear pressure is held whenever the rears
//    slip more than the fronts, so the rears never lock first.
class BrakeSystem {
public:
    explicit BrakeSystem(const BrakeParams& p = {}) : m_p(p) {}

    // Sets each wheel's brakeTorque from the pedal and the wheels' state.
    // longitudinalAccel: what the car's accelerometer reads along its heading (m/s², + forward).
    void update(double dt, double pedal, double handbrake, double longitudinalAccel, std::array<Wheel, 4>& wheels);
    void reset();

    bool absActive() const { return m_absActive; }
    double referenceSpeed() const { return m_vRef; }
    const BrakeParams& params() const { return m_p; }

    std::array<BrakeChannel, 4> channels;

private:
    BrakeParams m_p;
    double m_vRef = 0.0;
    bool m_absActive = false;
    double m_yawAllowance = 0.0; // how much more the front high-grip side may have, building up
};

} // namespace drive
