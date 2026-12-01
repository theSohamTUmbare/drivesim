#pragma once
#include <array>
#include <vector>

#include "Wheel.h"
#include "math/Curve.h"

namespace drive {

// ---------------------------------------------------------------- parts
struct EngineParams {
    double inertia = 0.18;      // kg·m², crank + flywheel + clutch disc
    double idleRpm = 850.0;
    double redlineRpm = 6800.0; // rev limiter cuts fuel above this
    Curve torqueCurve;          // full-throttle torque vs rpm (N·m): what a dyno measures
    Curve motoringCurve;        // closed-throttle torque vs rpm (N·m, negative): engine braking
};

struct ClutchParams {
    double maxTorque = 350.0; // N·m the fully clamped clutch can carry before slipping
};

struct GearboxParams {
    std::vector<double> ratios{3.36, 2.07, 1.43, 1.10, 0.87, 0.69}; // 1st..nth
    double reverseRatio = 3.20;
    double shiftTime = 0.25;          // s, clutch open while the gear changes
    double autoUpshiftRpm = 6300.0;   // automatic mode, at full throttle
    double autoDownshiftRpm = 2500.0; // automatic mode, at full throttle
    double lightUpshiftRpm = 2800.0;  // automatic mode, at light throttle (shift points blend with the pedal)
    double lightDownshiftRpm = 1500.0;
    double efficiency = 0.95;         // share of torque that survives the gear mesh + bearings
};

enum class DiffType { Open, Locked, ClutchLsd };

struct DifferentialParams {
    DiffType type = DiffType::Open;
    double finalDrive = 3.90;
    double preloadTorque = 0.0; // N·m (clutch LSD): locking torque at zero input
    double lockRatio = 0.0;     // clutch LSD: extra locking torque per N·m of input torque
    double efficiency = 0.95;   // hypoid final drive + differential bearings
};

enum class DriveLayout { RearWheelDrive, FrontWheelDrive };

struct DrivetrainParams {
    EngineParams engine;
    ClutchParams clutch;
    GearboxParams gearbox;
    DifferentialParams differential;
    DriveLayout layout = DriveLayout::RearWheelDrive;
};

// The reference sedan: 2.0 L naturally aspirated inline-4, 6-speed, open diff.
DrivetrainParams defaultDrivetrain();

// ---------------------------------------------------------------- state
struct DrivetrainState {
    double engineOmega = 0.0;      // rad/s
    double engineTorque = 0.0;     // N·m produced this step
    double throttle = 0.0;         // effective: driver + idle control - limiter / shift cut
    bool limiter = false;          // rev limiter cutting fuel
    int gear = 1;                  // -1 = reverse, 0 = neutral, 1..n
    bool automatic = true;         // automatic shifting (a driver aid, not physics)
    double clutchEngagement = 0.0; // 0 = open .. 1 = fully clamped
    bool clutchLocked = false;     // auto clutch has synchronised and is holding
    double clutchTorque = 0.0;     // N·m transmitted this step
    double clutchSlip = 0.0;       // rad/s, engine minus gearbox input
    double shiftTimer = 0.0;       // s remaining in a shift
};

// Engine -> clutch -> gearbox -> differential -> driven wheels, plus every
// wheel's brakes. All the rotating parts are solved together each step.
class Drivetrain {
public:
    explicit Drivetrain(const DrivetrainParams& p = defaultDrivetrain());

    void reset();

    // Integrates engine + all wheel spins for one step. Tire forces must
    // already be computed (Wheel::updateForces); brake torques set on wheels.
    void step(double dt, std::array<Wheel, 4>& wheels, double driverThrottle, double forwardSpeed);

    // +1 / -1: gear up / down (manual), or D / R selector at a standstill (automatic).
    void requestShift(int delta) { m_pendingShift += delta; }

    double rpm() const;
    double totalRatio() const; // engine turns per driven-wheel turn; negative in reverse, 0 in neutral
    int drivenLeft() const;
    int drivenRight() const;
    double engineTorqueAt(double rpm, double throttle) const;
    const DrivetrainParams& params() const { return m_p; }

    DrivetrainState state;

private:
    void updateGearbox(double dt, double outputRpm, double forwardSpeed, double wheelRadius, double driverThrottle);
    // Engine rpm a gear would give at this road speed (wheels rolling, not slipping).
    double roadRpm(int gear, double forwardSpeed, double wheelRadius) const;
    void updateClutch(double dt, double driverThrottle);
    void beginShift(int gear);

    DrivetrainParams m_p;
    int m_pendingShift = 0;
    double m_timeInGear = 0.0;     // automatic: hold a gear briefly after each shift (no hunting)
    double m_shiftPedal = 0.0;     // automatic: smoothed throttle that sets the shift points
    double m_prevInputTorque = 0.0; // differential input torque last step (LSD locking)
};

} // namespace drive
