#pragma once
#include <vector>

#include "Ground.h"

namespace drive {

enum class Weather { Dry, Wet, Snow };

// Terrain as a regular grid of heights (bilinear between grid points) with a
// surface type per grid cell. Wheels find it by raycast, like any Ground.
class HeightfieldGround final : public Ground {
public:
    // nx x nz grid points, `spacing` metres apart, grid point (0,0) at (originX, originZ).
    HeightfieldGround(int nx, int nz, double spacing, double originX, double originZ);

    int sizeX() const { return m_nx; }
    int sizeZ() const { return m_nz; }
    double spacing() const { return m_spacing; }
    double originX() const { return m_ox; }
    double originZ() const { return m_oz; }

    void setHeight(int i, int j, double h) { m_h[index(i, j)] = static_cast<float>(h); }
    double heightAt(int i, int j) const { return m_h[index(i, j)]; }
    void setSurface(int i, int j, Surface s) { m_s[index(i, j)] = s; }
    Surface baseSurfaceAt(int i, int j) const { return m_s[index(i, j)]; }

    // Smooth (bilinear) height and its normal at any world x, z (clamped to the edge).
    double height(double x, double z) const;
    Vec3 normal(double x, double z) const;
    // Surface under a world point, after weather (rain wets asphalt, snow covers everything).
    Surface surface(double x, double z) const;
    Surface weathered(Surface base) const;

    void setWeather(Weather w) { m_weather = w; }
    Weather weather() const { return m_weather; }

    bool raycast(const Vec3& origin, const Vec3& dir, double maxDistance, RayHit& hit) const override;

private:
    size_t index(int i, int j) const { return static_cast<size_t>(j) * static_cast<size_t>(m_nx) + static_cast<size_t>(i); }

    int m_nx, m_nz;
    double m_spacing, m_ox, m_oz;
    std::vector<float> m_h;
    std::vector<Surface> m_s;
    Weather m_weather = Weather::Dry;
};

} // namespace drive
