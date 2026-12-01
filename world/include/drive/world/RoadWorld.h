#pragma once
#include <memory>
#include <string>
#include <vector>

#include "drive/Heightfield.h"
#include "drive/math/Quat.h"

namespace drive::world {

struct Landmark {
    std::string name;
    Vec3 position;
};

// A generated test world: rolling hills with a winding two-lane road cut into
// them (graded, crowned, gravel shoulders), plus a speed hump, a pothole and a
// rough patch on the road.
struct RoadWorld {
    std::unique_ptr<HeightfieldGround> ground;
    Vec3 start;        // on the right-hand lane at the road's start (ground level)
    Quat startHeading; // facing along the road
    std::vector<Vec3> centerline;  // every 1 m, at road height
    std::vector<Landmark> landmarks;
    double roadHalfWidth = 3.5;    // m (two 3.5 m lanes)
    double shoulderWidth = 1.5;    // m of gravel each side
    double maxGrade = 0.08;        // road never steeper than 8 %
};

RoadWorld buildRoadWorld(unsigned seed = 7);

} // namespace drive::world
