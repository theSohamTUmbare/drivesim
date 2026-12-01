#include "drive/world/RoadWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace drive::world {

namespace {

constexpr double kPi = std::numbers::pi;

// Smooth value noise: random heights at integer grid points, eased between.
double hash(int i, int j, unsigned seed) {
    std::uint32_t h = static_cast<std::uint32_t>(i) * 374761393u + static_cast<std::uint32_t>(j) * 668265263u +
                      seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;
    return (h & 0xffffff) / double(0xffffff) * 2.0 - 1.0;
}

double valueNoise(double x, double z, unsigned seed) {
    const double fx = std::floor(x), fz = std::floor(z);
    const int i = static_cast<int>(fx), j = static_cast<int>(fz);
    auto ease = [](double t) { return t * t * (3.0 - 2.0 * t); };
    const double u = ease(x - fx), v = ease(z - fz);
    const double a = hash(i, j, seed), b = hash(i + 1, j, seed), c = hash(i, j + 1, seed), d = hash(i + 1, j + 1, seed);
    return (a * (1 - u) + b * u) * (1 - v) + (c * (1 - u) + d * u) * v;
}

// Natural-looking hills: several octaves of noise, big and gentle to small and subtle.
double hills(double x, double z, unsigned seed) {
    const double octaves[][2] = {{220.0, 14.0}, {90.0, 5.0}, {35.0, 1.2}, {12.0, 0.25}}; // wavelength, amplitude
    double h = 0.0;
    unsigned s = seed;
    for (const auto& o : octaves) h += o[1] * valueNoise(x / o[0], z / o[0], s++);
    return h;
}

// Road centreline: a winding road along +X (tightest bend ~50 m radius).
double roadZ(double x) { return 70.0 * std::sin(x / 95.0) + 22.0 * std::sin(x / 41.0 + 1.3); }
double roadSlope(double x) { return 70.0 / 95.0 * std::cos(x / 95.0) + 22.0 / 41.0 * std::cos(x / 41.0 + 1.3); }

double smoothstep(double e0, double e1, double x) {
    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

} // namespace

RoadWorld buildRoadWorld(unsigned seed) {
    RoadWorld w;
    const double half = 300.0, spacing = 0.5;
    const int n = static_cast<int>(2 * half / spacing) + 1;
    w.ground = std::make_unique<HeightfieldGround>(n, n, spacing, -half, -half);
    HeightfieldGround& g = *w.ground;

    // ---- road profile: the hills along the centreline, smoothed and graded
    const double x0 = -285.0, x1 = 285.0;
    const int samples = static_cast<int>(x1 - x0) + 1; // every 1 m of x
    std::vector<double> prof(static_cast<size_t>(samples));
    for (int k = 0; k < samples; ++k) prof[static_cast<size_t>(k)] = hills(x0 + k, roadZ(x0 + k), seed);
    auto smoothPass = [&](int radius) {
        std::vector<double> out(prof.size());
        for (int k = 0; k < samples; ++k) {
            double sum = 0.0;
            int cnt = 0;
            for (int m = std::max(0, k - radius); m <= std::min(samples - 1, k + radius); ++m, ++cnt)
                sum += prof[static_cast<size_t>(m)];
            out[static_cast<size_t>(k)] = sum / cnt;
        }
        prof = out;
    };
    smoothPass(40);
    for (int pass = 0; pass < 2; ++pass) { // limit the grade along the road's actual length
        for (int k = 1; k < samples; ++k) {
            const double len = std::sqrt(1.0 + roadSlope(x0 + k) * roadSlope(x0 + k));
            auto& h = prof[static_cast<size_t>(k)];
            h = std::clamp(h, prof[static_cast<size_t>(k - 1)] - w.maxGrade * len,
                           prof[static_cast<size_t>(k - 1)] + w.maxGrade * len);
        }
        for (int k = samples - 2; k >= 0; --k) {
            const double len = std::sqrt(1.0 + roadSlope(x0 + k) * roadSlope(x0 + k));
            auto& h = prof[static_cast<size_t>(k)];
            h = std::clamp(h, prof[static_cast<size_t>(k + 1)] - w.maxGrade * len,
                           prof[static_cast<size_t>(k + 1)] + w.maxGrade * len);
        }
    }
    smoothPass(10); // round off the crests and dips
    auto roadHeight = [&](double x) {
        const double k = std::clamp(x - x0, 0.0, samples - 1.000001);
        const int i = static_cast<int>(k);
        const double f = k - i;
        return prof[static_cast<size_t>(i)] * (1 - f) + prof[static_cast<size_t>(i + 1)] * f;
    };

    // ---- features on the road (x along the road, d = offset across it, + = right)
    const double laneRight = 0.5 * w.roadHalfWidth;
    auto features = [&](double x, double d) {
        double h = 0.0;
        // Speed hump: ~3.7 m long, 7 cm high, across the whole road.
        if (x > -150.0 && x < -146.3) h += 0.07 * 0.5 * (1 - std::cos(2 * kPi * (x + 150.0) / 3.7));
        // Pothole in the right lane: 6 cm deep, ~1.2 m across.
        const double pr = std::hypot(x + 60.0, d - laneRight - 0.3);
        if (pr < 0.6) h -= 0.06 * smoothstep(0.6, 0.3, pr);
        // Rough patch: broken surface over 50 m.
        if (x > 40.0 && x < 90.0) h += 0.02 * valueNoise(x / 1.5, d / 1.5, seed + 99);
        return h;
    };

    // ---- terrain + road
    const double roadEdge = w.roadHalfWidth, shoulderEdge = w.roadHalfWidth + w.shoulderWidth, blend = 10.0;
    for (int j = 0; j < n; ++j) {
        const double z = -half + j * spacing;
        for (int i = 0; i < n; ++i) {
            const double x = -half + i * spacing;
            double h = hills(x, z, seed);
            Surface s = Surface::Grass;
            if (x > x0 && x < x1) {
                const double d = (z - roadZ(x)) / std::sqrt(1.0 + roadSlope(x) * roadSlope(x)); // across the road
                const double ad = std::abs(d);
                if (ad < shoulderEdge + blend) {
                    double roadSurfaceH = roadHeight(x);
                    if (ad < roadEdge) roadSurfaceH += -0.02 * ad + features(x, d); // 2 % crown sheds rain
                    else roadSurfaceH += -0.02 * roadEdge - 0.03 * (ad - roadEdge); // shoulder falls away
                    const double t = smoothstep(shoulderEdge, shoulderEdge + blend, ad);
                    h = roadSurfaceH * (1 - t) + h * t; // embankment blends into the hillside
                    s = ad < roadEdge ? Surface::DryAsphalt : ad < shoulderEdge ? Surface::Gravel : Surface::Grass;
                }
            }
            g.setHeight(i, j, h);
            g.setSurface(i, j, s);
        }
    }

    // ---- start, centreline, landmarks
    for (double x = x0 + 1; x < x1 - 1; x += 1.0) w.centerline.push_back({x, roadHeight(x), roadZ(x)});
    const double sx = x0 + 15.0, slope = roadSlope(sx);
    const double nrm = std::sqrt(1 + slope * slope);
    // Right-hand lane: the road's right is (-slope, 0, 1)/nrm when heading +X.
    w.start = {sx - slope / nrm * laneRight, 0.0, roadZ(sx) + laneRight / nrm};
    w.start.y = g.height(w.start.x, w.start.z);
    w.startHeading = Quat::fromAxisAngle({0, 1, 0}, std::atan2(-slope, 1.0));
    w.landmarks = {{"speed hump", {-148.0, roadHeight(-148.0), roadZ(-148.0)}},
                   {"pothole (right lane)", {-60.0, roadHeight(-60.0), roadZ(-60.0)}},
                   {"rough patch", {65.0, roadHeight(65.0), roadZ(65.0)}}};
    return w;
}

} // namespace drive::world
