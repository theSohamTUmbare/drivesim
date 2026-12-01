#pragma once
#include "drive/Vehicle.h"
#include "drive/world/RoadWorld.h"

namespace drive::world {

// Robot driver for a RoadWorld: pure pursuit on the right-hand lane, with a
// speed chosen from the curvature ahead and the grip of the road surface
// (v = sqrt(0.45 * grip * g * R), half the tire's limit or so).
// Writes target pedal and steering values; the caller applies them.
struct RoadDriver {
    size_t index = 0;          // nearest centreline point (tracked as the car moves)
    double targetSpeed = 0.0;  // m/s, last chosen
    double cornerRadius = 0.0; // m, tightest bend seen ahead
    double crossTrack = 0.0;   // m, distance right of the lane centre (+ = too far right)

    void drive(const Vehicle& car, const RoadWorld& w, double& throttle, double& brake, double& steer);
    bool finished(const RoadWorld& w) const { return index + 45 >= w.centerline.size(); }
};

} // namespace drive::world
