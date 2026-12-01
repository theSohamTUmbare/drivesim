#pragma once
#include "math/Vec3.h"

namespace drive {

struct RayHit {
    double distance = 0.0;
    Vec3 point;
    Vec3 normal{0, 1, 0};
    // Later: surface material id (asphalt, gravel, wet, snow...) for the tire model.
};

// Anything wheels can touch. Flat plane today; heightfield / road mesh / real
// GIS terrain later — the physics only ever sees this interface.
class Ground {
public:
    virtual ~Ground() = default;
    // `dir` must be normalized. Returns true on a hit within maxDistance.
    virtual bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const = 0;
};

class FlatGround final : public Ground {
public:
    explicit FlatGround(double height = 0.0) : m_height(height) {}

    bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const override {
        if (dir.y >= -1e-9) return false; // parallel or pointing up
        const double t = (m_height - origin.y) / dir.y;
        if (t < 0.0 || t > maxDistance) return false;
        hit.distance = t;
        hit.point = origin + dir * t;
        hit.normal = {0, 1, 0};
        return true;
    }

private:
    double m_height;
};

} // namespace drive
