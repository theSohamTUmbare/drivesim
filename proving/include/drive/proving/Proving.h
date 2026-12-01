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

struct SkidpadResult {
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

AccelerationResult runAcceleration(const VehicleParams& car);
BrakingResult runBraking(const VehicleParams& car, BrakeStyle style, double fromKmh = 100.0);
SkidpadResult runSkidpad(const VehicleParams& car, double radius = 40.0);
DynoResult runDyno(const VehicleParams& car);

struct Report {
    std::string carName;
    AccelerationResult accel;
    BrakingResult brakeStamp, brakeThreshold;
    SkidpadResult skidpad;
    DynoResult dyno;
};

Report runAll(const VehicleParams& car);

} // namespace drive::proving
