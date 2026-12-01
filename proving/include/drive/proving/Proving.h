#pragma once
#include <string>
#include <vector>

#include "drive/Vehicle.h"

// The proving ground: standard test procedures driven by a robot driver,
// identical for every car, so results can be compared like a manufacturer's.
namespace drive::proving {

struct AccelerationResult {
    double t0to100 = -1.0;     // s, 0-100 km/h
    double quarterMile = -1.0; // s, standing 402.3 m
    double trapSpeed = 0.0;    // km/h at the quarter mile
    double t80to120 = -1.0;    // s, overtaking acceleration (rolling, same run)
};

enum class BrakeStyle {
    Stamp,     // full pedal at once: without ABS the wheels lock
    Threshold  // a skilled driver keeps the tires just at their grip peak
};

struct BrakingResult {
    double distance = -1.0;   // m, 100 -> 0 km/h
    double meanDecelG = 0.0;  // g
    double drift = 0.0;       // m, sideways deviation at the stop
    bool wheelsLocked = false;
};

// One steady state on the constant-radius circle.
struct CorneringPoint {
    double speedKmh, latG;
    double steerDeg;       // road-wheel steer (average of the fronts)
    double bodySlipDeg;    // angle between the car's heading and its travel at the CoM
    double frontSlipDeg;   // tire slip angles (average per axle)
    double rearSlipDeg;
};

struct SkidpadResult {
    std::vector<CorneringPoint> curve; // every speed step held, slowest first
    // Understeer gradient: extra steer needed per g of cornering beyond the
    // geometric (Ackermann) angle, fitted below 0.4 g. + = understeer.
    double understeerDegPerG = 0.0;
    std::string limitedBy;             // which check ended the run
    double radius = 0.0;    // m
    double maxLatG = 0.0;   // highest steady lateral acceleration held on the circle
    double speedKmh = 0.0;  // at that point
    double steerDeg = 0.0;  // road-wheel steer needed there
    double ackermannDeg = 0.0; // steer the geometry alone would need (more = understeer)
};

struct DynoPoint { double rpm, torqueNm, powerKw; };

struct DynoResult {
    std::vector<DynoPoint> engine;   // full-throttle curve at the flywheel
    double peakTorqueNm = 0.0, peakTorqueRpm = 0.0;
    double peakPowerKw = 0.0, peakPowerRpm = 0.0;
    double peakWheelPowerKw = 0.0;   // measured at the tires, accelerating in 4th gear
};

// ISO 3888-2:2011 obstacle avoidance ("moose test") track, Table 1.
struct MooseTrack {
    double sectionStart[5]{};  // m along the course
    double sectionLength[5]{12.0, 13.5, 11.0, 12.5, 12.0};
    // Lane limits of the coned sections 1, 3, 5 (lateral, + = right of the entry line).
    double left[5]{}, right[5]{};
    double total = 61.0;
};
MooseTrack mooseTrack(double vehicleWidth);

struct MooseRun {
    bool passed = false;
    std::string failure;     // "", "hit a cone in section N", "spun"
    double peakLatG = 0.0;
    double peakSideslipDeg = 0.0; // how sideways the body got
    double peakRollDeg = 0.0;
};

struct MooseResult {
    double maxPassKmh = -1.0;  // highest entry speed with no cones hit
    double firstFailKmh = -1.0;
    std::string failure;       // why that first failure failed
    MooseRun atMax;            // the best passing run's numbers
};

AccelerationResult runAcceleration(const VehicleParams& car);
BrakingResult runBraking(const VehicleParams& car, BrakeStyle style, double fromKmh = 100.0);
SkidpadResult runSkidpad(const VehicleParams& car, double radius = 40.0);
DynoResult runDyno(const VehicleParams& car);

// One run through the moose track at an entry speed; and the search for the
// highest speed that passes (2 km/h steps from 50 km/h).
MooseRun runMooseAt(const VehicleParams& car, double entryKmh);
MooseResult runMooseTest(const VehicleParams& car);

struct Report {
    std::string carName;
    AccelerationResult accel;
    BrakingResult brakeStamp, brakeThreshold;
    SkidpadResult skidpad;
    DynoResult dyno;
    MooseResult moose;
};

Report runAll(const VehicleParams& car);

} // namespace drive::proving
