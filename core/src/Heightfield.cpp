#include "drive/Heightfield.h"

#include <algorithm>
#include <cmath>

namespace drive {

HeightfieldGround::HeightfieldGround(int nx, int nz, double spacing, double originX, double originZ)
    : m_nx(nx), m_nz(nz), m_spacing(spacing), m_ox(originX), m_oz(originZ),
      m_h(static_cast<size_t>(nx) * static_cast<size_t>(nz), 0.0f),
      m_s(static_cast<size_t>(nx) * static_cast<size_t>(nz), Surface::DryAsphalt) {}

double HeightfieldGround::height(double x, double z) const {
    const double gx = std::clamp((x - m_ox) / m_spacing, 0.0, m_nx - 1.000001);
    const double gz = std::clamp((z - m_oz) / m_spacing, 0.0, m_nz - 1.000001);
    const int i = static_cast<int>(gx), j = static_cast<int>(gz);
    const double fx = gx - i, fz = gz - j;
    const double h00 = m_h[index(i, j)], h10 = m_h[index(i + 1, j)];
    const double h01 = m_h[index(i, j + 1)], h11 = m_h[index(i + 1, j + 1)];
    return (h00 * (1 - fx) + h10 * fx) * (1 - fz) + (h01 * (1 - fx) + h11 * fx) * fz;
}

Vec3 HeightfieldGround::normal(double x, double z) const {
    // Central differences over one grid spacing: smooth across cell edges.
    const double e = m_spacing;
    const double dhdx = (height(x + e, z) - height(x - e, z)) / (2 * e);
    const double dhdz = (height(x, z + e) - height(x, z - e)) / (2 * e);
    return Vec3{-dhdx, 1.0, -dhdz}.normalized();
}

Surface HeightfieldGround::weathered(Surface base) const {
    if (m_weather == Weather::Wet && base == Surface::DryAsphalt) return Surface::WetAsphalt;
    if (m_weather == Weather::Snow && base != Surface::Ice) return Surface::Snow;
    return base;
}

Surface HeightfieldGround::surface(double x, double z) const {
    const int i = std::clamp(static_cast<int>(std::floor((x - m_ox) / m_spacing + 0.5)), 0, m_nx - 1);
    const int j = std::clamp(static_cast<int>(std::floor((z - m_oz) / m_spacing + 0.5)), 0, m_nz - 1);
    return weathered(m_s[index(i, j)]);
}

bool HeightfieldGround::raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const {
    // March along the ray until it passes below the surface, then bisect.
    auto above = [&](double t) {
        const Vec3 p = origin + dir * t;
        return p.y - height(p.x, p.z);
    };
    double prevT = 0.0;
    if (above(0.0) < 0.0) return false; // starts underground
    const double step = std::min(0.05, 0.25 * m_spacing);
    for (double t = step;; t += step) {
        t = std::min(t, maxDistance);
        const double f = above(t);
        if (f <= 0.0) {
            double lo = prevT, hi = t;
            for (int k = 0; k < 30; ++k) {
                const double mid = 0.5 * (lo + hi);
                (above(mid) > 0.0 ? lo : hi) = mid;
            }
            hit.distance = hi;
            hit.point = origin + dir * hi;
            hit.normal = normal(hit.point.x, hit.point.z);
            hit.surface = surface(hit.point.x, hit.point.z);
            return true;
        }
        if (t >= maxDistance) return false;
        prevT = t;
    }
}

} // namespace drive
