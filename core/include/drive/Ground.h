#pragma once
#include <cstdint>

#include "math/Vec3.h"

namespace drive {

// What the tire is standing on. Each surface scales the tire's grip and adds
// rolling resistance (soft and loose ground deforms under the tire).
enum class Surface : std::uint8_t { DryAsphalt, WetAsphalt, Gravel, Grass, Snow, Ice, Count };

struct SurfaceProps {
    const char* name;
    double grip;                  // multiplies the tire's friction (dry asphalt = 1)
    double extraRollingResistance; // added to the tire's own Crr
};

// Approximate typical values from tire-friction literature (orientation, not
// measurements for a specific tire).
const SurfaceProps& surfaceProps(Surface s);

struct RayHit {
    double distance = 0.0;
    Vec3 point;
    Vec3 normal{0, 1, 0};
    Surface surface = Surface::DryAsphalt;
};

// Anything wheels can touch. The physics only ever sees this interface.
class Ground {
public:
    virtual ~Ground() = default;
    // `dir` must be normalized. Returns true on a hit within maxDistance.
    virtual bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const = 0;
};

class FlatGround final : public Ground {
public:
    explicit FlatGround(double height = 0.0, Surface surface = Surface::DryAsphalt)
        : m_height(height), m_surface(surface) {}

    bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const override {
        if (dir.y >= -1e-9) return false; // parallel or pointing up
        const double t = (m_height - origin.y) / dir.y;
        if (t < 0.0 || t > maxDistance) return false;
        hit.distance = t;
        hit.point = origin + dir * t;
        hit.normal = {0, 1, 0};
        hit.surface = m_surface;
        return true;
    }

private:
    double m_height;
    Surface m_surface;
};

} // namespace drive
