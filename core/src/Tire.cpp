#include "drive/Tire.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

namespace drive {

MagicCurve MagicCurve::withPeakAtOne(double C, double E) {
    assert(C > 1.0 && C < 2.0 && "C must be in (1,2) for the curve to have a peak");
    assert(E < 1.0);
    // Peak where C*atan(g) = pi/2, i.e. g = tan(pi/(2C)), with g(B) = (1-E)B + E*atan(B)
    // at s = 1. g is monotonic in B for E < 1, so bisection is exact and robust.
    const double target = std::tan(std::numbers::pi / (2.0 * C));
    double lo = 1e-9, hi = 1e4;
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double g = (1.0 - E) * mid + E * std::atan(mid);
        (g < target ? lo : hi) = mid;
    }
    return {0.5 * (lo + hi), C, E};
}

double MagicCurve::eval(double s) const {
    const double x = B * s;
    return std::sin(C * std::atan(x - E * (x - std::atan(x))));
}

TireModel::TireModel(const TireParams& p)
    : m_p(p),
      m_long(MagicCurve::withPeakAtOne(p.shapeLongC, p.shapeLongE)),
      m_lat(MagicCurve::withPeakAtOne(p.shapeLatC, p.shapeLatE)),
      m_tanPeakAngle(std::tan(p.peakSlipAngle)) {}

double TireModel::loadFactor(double Fz) const {
    return std::max(0.2, 1.0 - m_p.loadSensitivity * (Fz / m_p.nominalLoad - 1.0));
}

TireForce TireModel::forces(double slipRatio, double tanSlipAngle, double Fz, double leanLeft, double surfaceGrip) const {
    TireForce out;
    if (Fz <= 0.0) return out;

    // Camber acts like extra slip angle toward the lean, so camber thrust
    // shares the same grip budget and saturates with it.
    const double tanEff = tanSlipAngle + m_p.camberThrustRatio * leanLeft;

    // Combined slip by normalisation: each slip is measured relative to its own
    // peak, so s = 1 means "at the limit" in any direction. One magnitude drives
    // both curves, and the force is split along the slip direction. This yields a
    // friction *ellipse*: you can't have full braking and full cornering at once.
    const double sx = slipRatio / m_p.peakSlipRatio;
    const double sy = tanEff / m_tanPeakAngle;
    const double s = std::sqrt(sx * sx + sy * sy);

    const double grip = Fz * loadFactor(Fz) * surfaceGrip;
    const double maxX = m_p.muLong * grip;
    const double maxY = m_p.muLat * grip;

    // f(s)/s, with the analytic limit near zero slip.
    double ratioX, ratioY;
    if (s < 1e-9) {
        ratioX = m_long.slopeAtZero();
        ratioY = m_lat.slopeAtZero();
    } else {
        ratioX = m_long.eval(s) / s;
        ratioY = m_lat.eval(s) / s;
    }

    out.Fx = maxX * ratioX * sx;
    out.Fy = maxY * ratioY * sy;
    out.usage = std::sqrt((out.Fx / maxX) * (out.Fx / maxX) + (out.Fy / maxY) * (out.Fy / maxY));
    // Pneumatic trail fades linearly to zero at the limit (s = 1).
    out.trail = m_p.pneumaticTrail * std::max(0.0, 1.0 - s);
    return out;
}

} // namespace drive
