// drive_proving: run the proving-ground procedures on one or more cars and
// print a side-by-side results sheet.
//
//   drive_proving                                   both sample cars
//   drive_proving data/cars/a.json data/cars/b.json your own
//   drive_proving ... --out report.md               also write Markdown

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "drive/load/CarLoader.h"
#include "drive/proving/Proving.h"

using namespace drive;
namespace fs = std::filesystem;

namespace {

std::string fmt(const char* f, double v) {
    if (v < 0.0) return "n/a";
    char buf[64];
    std::snprintf(buf, sizeof buf, f, v);
    return buf;
}

struct Row {
    std::string label;
    std::function<std::string(const proving::Report&)> value;
    std::string reference; // typical published figures for the class, if any
};

} // namespace

int main(int argc, char** argv) {
    const fs::path data = DRIVE_DATA_DIR;
    std::vector<fs::path> cars;
    fs::path out;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
        else cars.emplace_back(argv[i]);
    }
    if (cars.empty())
        cars = {data / "cars" / "sedan_rwd.json", data / "cars" / "sedan_rwd_modern.json", data / "cars" / "sedan_rwd_sport.json"};

    std::vector<proving::Report> reports;
    for (const auto& c : cars) {
        try {
            const VehicleParams p = load::loadCar(c, data / "parts");
            std::fprintf(stderr, "testing %s ...\n", p.name.c_str());
            reports.push_back(proving::runAll(p));
        } catch (const load::LoadError& e) {
            std::fprintf(stderr, "Could not load car: %s\n", e.what());
            return 1;
        }
    }

    // Reference column: typical published figures for a ~150 hp, ~1400 kg
    // mid-size sedan on touring tires (approximate, for orientation only).
    const std::vector<Row> rows = {
        {"0-100 km/h (s)", [](auto& r) { return fmt("%.2f", r.accel.t0to100); }, "8.5 - 10"},
        {"80-120 km/h (s)", [](auto& r) { return fmt("%.2f", r.accel.t80to120); }, ""},
        {"Quarter mile (s)", [](auto& r) { return fmt("%.2f", r.accel.quarterMile); }, "16.5 - 17.5"},
        {"  trap speed (km/h)", [](auto& r) { return fmt("%.0f", r.accel.trapSpeed); }, ""},
        {"100-0 km/h, full pedal (m)", [](auto& r) { return fmt("%.1f", r.brakeStamp.distance) + (r.brakeStamp.wheelsLocked ? " (locked)" : ""); }, ""},
        {"100-0 km/h, threshold (m)", [](auto& r) { return fmt("%.1f", r.brakeThreshold.distance); }, "36 - 41 (with ABS)"},
        {"  mean decel, threshold (g)", [](auto& r) { return fmt("%.2f", r.brakeThreshold.meanDecelG); }, ""},
        {"Understeer gradient (deg/g)", [](auto& r) { return fmt("%.2f", r.skidpad.understeerDegPerG); }, "2 - 3"},
        {"Skidpad 40 m radius (g)", [](auto& r) { return fmt("%.2f", r.skidpad.maxLatG); }, "0.80 - 0.88"},
        {"  speed on skidpad (km/h)", [](auto& r) { return fmt("%.0f", r.skidpad.speedKmh); }, ""},
        {"  steer vs geometry (deg)", [](auto& r) { return fmt("%.1f", r.skidpad.steerDeg) + " vs " + fmt("%.1f", r.skidpad.ackermannDeg); }, ""},
        {"Moose test ISO 3888-2 (km/h)", [](auto& r) { return fmt("%.0f", r.moose.maxPassKmh); }, ""},
        {"  first fail", [](auto& r) { return r.moose.firstFailKmh < 0 ? std::string("none") : fmt("%.0f", r.moose.firstFailKmh) + ": " + r.moose.failure; }, ""},
        {"  at max: lat g / slip / roll", [](auto& r) { return fmt("%.2f", r.moose.atMax.peakLatG) + " / " + fmt("%.1f", r.moose.atMax.peakSideslipDeg) + " / " + fmt("%.1f", r.moose.atMax.peakRollDeg); }, ""},
        {"Peak torque (Nm @ rpm)", [](auto& r) { return fmt("%.0f", r.dyno.peakTorqueNm) + " @ " + fmt("%.0f", r.dyno.peakTorqueRpm); }, ""},
        {"Peak power (kW @ rpm)", [](auto& r) { return fmt("%.0f", r.dyno.peakPowerKw) + " @ " + fmt("%.0f", r.dyno.peakPowerRpm); }, ""},
        {"  at the wheels, 4th (kW)", [](auto& r) { return fmt("%.0f", r.dyno.peakWheelPowerKw); }, ""},
    };

    // ---- console table
    std::printf("\n%-30s", "PROVING GROUND");
    for (const auto& r : reports) std::printf("| %-26.26s", r.carName.c_str());
    std::printf("| %s\n", "typical sedan");
    for (const auto& row : rows) {
        std::printf("%-30s", row.label.c_str());
        for (const auto& r : reports) std::printf("| %-26s", row.value(r).c_str());
        std::printf("| %s\n", row.reference.c_str());
    }

    // ---- markdown
    if (!out.empty()) {
        std::ofstream md(out);
        md << "# Proving ground results\n\n| Test |";
        for (const auto& r : reports) md << ' ' << r.carName << " |";
        md << " Typical sedan |\n|---|";
        for (size_t i = 0; i < reports.size(); ++i) md << "---|";
        md << "---|\n";
        for (const auto& row : rows) {
            md << "| " << row.label << " |";
            for (const auto& r : reports) md << ' ' << row.value(r) << " |";
            md << ' ' << row.reference << " |\n";
        }
        md << "\n## Engine dyno (full throttle, at the flywheel)\n\n| rpm |";
        for (const auto& r : reports) md << ' ' << r.carName << " Nm / kW |";
        md << "\n|---|";
        for (size_t i = 0; i < reports.size(); ++i) md << "---|";
        md << '\n';
        for (size_t i = 0; i < reports.front().dyno.engine.size(); i += 2) {
            md << "| " << fmt("%.0f", reports.front().dyno.engine[i].rpm) << " |";
            for (const auto& r : reports)
                if (i < r.dyno.engine.size())
                    md << ' ' << fmt("%.0f", r.dyno.engine[i].torqueNm) << " / " << fmt("%.0f", r.dyno.engine[i].powerKw) << " |";
            md << '\n';
        }
        std::fprintf(stderr, "wrote %s\n", out.string().c_str());
    }
    return 0;
}
