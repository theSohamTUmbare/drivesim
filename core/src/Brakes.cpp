#include "drive/Brakes.h"

#include <algorithm>
#include <cmath>

namespace drive {

namespace {
constexpr double kG = 9.81;
// Controller constants, of the order used by classic hydraulic ABS units.
constexpr double kWheelDecelTrigger = 1.0 * kG; // a wheel slowing this much faster than the car is starting to lock
constexpr double kDumpRate = 8.0;     // pressure share per s released by the outlet valve
constexpr double kQuickReapply = 8.0;  // per s, as a share of the remembered lock pressure: back up to just under it
constexpr double kCreepRate = 1.0;     // per s, as a share of the lock pressure: then creeping up to find the limit again
constexpr double kYawBuildRate = 0.6;  // per s: front left/right pressure difference allowed to grow
constexpr double kRefMarginMin = 0.02 * kG; // the estimate may fall this much faster than the car,
constexpr double kRefMarginShare = 0.10;    // plus this share of the car's deceleration (small on snow)
constexpr double kMinSlipSpeed = 0.7;       // m/s: at low speed a wheel isn't "locking" below this slip speed
constexpr double kMinSpeed = 1.5;     // m/s: below this ABS hands over and the wheels may stop
constexpr double kDecelFilter = 0.005; // s, smoothing of the wheel deceleration signal
} // namespace

void BrakeSystem::reset() {
    channels = {};
    m_vRef = 0.0;
    m_absActive = false;
    m_yawAllowance = 0.1;
}

void BrakeSystem::update(double dt, double pedal, double handbrake, double longitudinalAccel,
                         std::array<Wheel, 4>& wheels) {
    pedal = std::clamp(pedal, 0.0, 1.0);
    handbrake = std::clamp(handbrake, 0.0, 1.0);

    // ---- wheel sensors: the only thing the ABS can measure
    double vMax = 0.0;
    std::array<double, 4> vw{};
    for (size_t i = 0; i < 4; ++i) {
        vw[i] = wheels[i].state.omega * wheels[i].radius();
        vMax = std::max(vMax, vw[i]);
    }
    // Reference (estimated car) speed: follow the FASTEST wheel down, but never faster
    // than the car's measured deceleration plus a small margin. Freely rolling wheels
    // pull the estimate straight back to the truth (no lasting offset, which would
    // make the ABS see slip that isn't there and hold the brakes off); wheels that all
    // start to lock together can't drag it down with them, so their slip is still seen.
    const double carDecelNow = std::max(0.0, -longitudinalAccel);
    const double plausibleDecel = carDecelNow * (1.0 + kRefMarginShare) + kRefMarginMin;
    m_vRef = (m_p.abs && pedal > 0.0) ? std::max(vMax, m_vRef - plausibleDecel * dt) : vMax;

    const double carDecel = -longitudinalAccel;
    for (size_t i = 0; i < 4; ++i) {
        BrakeChannel& c = channels[i];
        // Wheel deceleration relative to the car's: + = this wheel is slowing faster
        // than the car, i.e. its slip is growing.
        const double raw = (c.prevWheelSpeed - vw[i]) / dt - carDecel;
        c.wheelDecel += (raw - c.wheelDecel) * std::min(1.0, dt / kDecelFilter);
        c.prevWheelSpeed = vw[i];
        c.slip = m_vRef > 0.5 ? std::max(0.0, (m_vRef - vw[i]) / m_vRef) : 0.0;
        // Normalised slip: 1 = at the target. At low speed a small speed difference is a
        // big percentage, so a minimum slip speed keeps ABS from releasing too early.
        c.slipLevel = std::max(0.0, m_vRef - vw[i]) / std::max(m_p.absTargetSlip * m_vRef, kMinSlipSpeed);
    }

    const bool absOn = m_p.abs && pedal > 0.0 && m_vRef > kMinSpeed;
    const double follow = std::min(1.0, dt / m_p.hydraulicLag);
    const std::array<double, 4> before{channels[0].pressure, channels[1].pressure, channels[2].pressure,
                                       channels[3].pressure};

    for (BrakeChannel& c : channels) {
        if (!absOn) {
            c.mode = AbsMode::Off;
            c.pressure += (pedal - c.pressure) * follow; // plain hydraulics
            continue;
        }
        switch (c.mode) {
            case AbsMode::Off:
            case AbsMode::Reapply:
                if (c.slipLevel > 1.0 || (c.wheelDecel > kWheelDecelTrigger && c.slipLevel > 0.6)) {
                    c.mode = AbsMode::Dump; // the wheel is starting to lock: remember this pressure
                    c.lockPressure = c.pressure;
                } else if (c.mode == AbsMode::Off) {
                    c.pressure += (pedal - c.pressure) * follow;
                } else {
                    // Quickly back to just under the remembered lock pressure, then creep.
                    // Rates scale with the lock pressure, so the cycle behaves alike on dry and on snow.
                    const double rate = c.pressure < 0.85 * c.lockPressure ? kQuickReapply : kCreepRate;
                    c.pressure = std::min(pedal, c.pressure + rate * std::max(c.lockPressure, 0.05) * dt);
                }
                break;
            case AbsMode::Dump:
                c.pressure = std::max(0.0, c.pressure - kDumpRate * dt);
                // Release in a limited step, then hold and let the wheel spin back up:
                // on slippery roads a wheel recovers slowly, and draining all the
                // pressure would waste most of the grip.
                if (c.wheelDecel < 0.0 || c.pressure <= 0.6 * c.lockPressure) c.mode = AbsMode::Hold;
                break;
            case AbsMode::Hold:
                if (c.slipLevel < 0.6) c.mode = AbsMode::Reapply; // recovered
                else if (c.slipLevel > 1.5 || c.wheelDecel > kWheelDecelTrigger) c.mode = AbsMode::Dump; // still going
                break;
        }
    }

    if (m_p.abs) {
        // Select-low on the rear axle: both rears follow the wheel with less grip.
        // Yaw-moment build-up delay on the front axle: the side with more grip may
        // only gain pressure over the other side gradually (~1.5 s to full).
        if (absOn) {
            const double low = std::min(channels[2].pressure, channels[3].pressure);
            channels[2].pressure = channels[3].pressure = low;
            m_yawAllowance = std::min(1.0, m_yawAllowance + kYawBuildRate * dt);
            const size_t hi = channels[0].pressure > channels[1].pressure ? 0 : 1;
            channels[hi].pressure = std::min(channels[hi].pressure, channels[1 - hi].pressure + m_yawAllowance);
        } else {
            m_yawAllowance = 0.1;
        }
        // EBD: before the ABS cuts in, never let the rears slip more than the fronts.
        const double frontSlip = std::max(channels[0].slip, channels[1].slip);
        const double rearSlip = std::max(channels[2].slip, channels[3].slip);
        if (pedal > 0.0 && m_vRef > kMinSpeed && rearSlip > frontSlip + 0.02)
            for (size_t i = 2; i < 4; ++i)
                if (channels[i].mode == AbsMode::Off) channels[i].pressure = std::min(channels[i].pressure, before[i]);
    }

    m_absActive = false;
    for (const BrakeChannel& c : channels) m_absActive = m_absActive || c.mode != AbsMode::Off;

    for (size_t i = 0; i < 4; ++i) {
        const bool rear = i >= 2;
        wheels[i].state.brakeTorque = channels[i].pressure * (rear ? m_p.torqueRear : m_p.torqueFront) +
                                      (rear ? handbrake * m_p.handbrakeTorque : 0.0); // handbrake is mechanical
    }
}

} // namespace drive
