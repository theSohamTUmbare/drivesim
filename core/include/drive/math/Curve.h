#pragma once
#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

namespace drive {

// Piecewise-linear curve through measured points (x strictly increasing),
// held flat beyond the ends. This is how real parts are specified: a dyno
// sheet is a table of torque at rpm, not a formula.
class Curve {
public:
    Curve() = default;
    explicit Curve(std::vector<std::pair<double, double>> points) : m_pts(std::move(points)) {
        if (m_pts.empty()) throw std::invalid_argument("Curve needs at least one point");
        for (size_t i = 1; i < m_pts.size(); ++i)
            if (!(m_pts[i].first > m_pts[i - 1].first))
                throw std::invalid_argument("Curve x values must be strictly increasing");
    }

    static Curve constant(double y) { return Curve({{0.0, y}}); }

    double operator()(double x) const {
        if (m_pts.empty()) return 0.0;
        if (x <= m_pts.front().first) return m_pts.front().second;
        if (x >= m_pts.back().first) return m_pts.back().second;
        const auto it = std::upper_bound(m_pts.begin(), m_pts.end(), x,
                                         [](double v, const auto& p) { return v < p.first; });
        const auto& [x1, y1] = *it;
        const auto& [x0, y0] = *(it - 1);
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
    }

    double maxY() const {
        double m = m_pts.empty() ? 0.0 : m_pts.front().second;
        for (const auto& p : m_pts) m = std::max(m, p.second);
        return m;
    }

    const std::vector<std::pair<double, double>>& points() const { return m_pts; }

private:
    std::vector<std::pair<double, double>> m_pts;
};

} // namespace drive
