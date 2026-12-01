#include "drive/load/CarLoader.h"

#include <fstream>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace drive::load {

namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;

constexpr double kDeg = std::numbers::pi / 180.0;

[[noreturn]] void fail(const std::string& where, const std::string& msg) { throw LoadError(where + ": " + msg); }

std::string fmt(double v) {
    std::ostringstream o;
    o << v;
    return o.str();
}

json parseText(std::string_view text, const std::string& source) {
    try {
        return json::parse(text.begin(), text.end(), nullptr, /*allow_exceptions*/ true, /*ignore_comments*/ true);
    } catch (const json::parse_error& e) {
        fail(source, std::string("invalid JSON: ") + e.what());
    }
}

json parseFile(const fs::path& file, const std::string& display) {
    std::ifstream in(file, std::ios::binary);
    if (!in) fail(display, "cannot open " + file.string());
    std::stringstream ss;
    ss << in.rdbuf();
    return parseText(ss.str(), display);
}

// Reads the fields of one JSON object with range checks, and rejects any
// field nobody asked for (almost always a typo, which must never be silent).
class Fields {
public:
    Fields(const json& j, std::string where) : m_j(j), m_where(std::move(where)) {
        if (!m_j.is_object()) fail(m_where, "expected an object { ... }");
    }

    std::string path(const std::string& key) const { return m_where + " > " + key; }
    bool has(const char* key) const { return m_j.contains(key); }

    const json& raw(const char* key) {
        if (!m_j.contains(key)) fail(path(key), "missing required field");
        m_used.insert(key);
        return m_j.at(key);
    }

    double num(const char* key, double lo, double hi) {
        const json& v = raw(key);
        if (!v.is_number()) fail(path(key), "expected a number");
        const double d = v.get<double>();
        if (!(d >= lo && d <= hi))
            fail(path(key), "expected a number in [" + fmt(lo) + ", " + fmt(hi) + "], got " + fmt(d));
        return d;
    }
    double num(const char* key, double lo, double hi, double fallback) {
        return has(key) ? num(key, lo, hi) : fallback;
    }

    std::string str(const char* key) {
        const json& v = raw(key);
        if (!v.is_string()) fail(path(key), "expected a string");
        return v.get<std::string>();
    }

    bool boolean(const char* key) {
        const json& v = raw(key);
        if (!v.is_boolean()) fail(path(key), "expected true or false");
        return v.get<bool>();
    }

    std::string choice(const char* key, std::initializer_list<const char*> options) {
        const std::string s = str(key);
        std::string all;
        for (const char* o : options) {
            if (s == o) return s;
            all += std::string(all.empty() ? "" : ", ") + "\"" + o + "\"";
        }
        fail(path(key), "expected one of " + all + ", got \"" + s + "\"");
    }

    std::vector<double> list(const char* key, double lo, double hi, size_t minN, size_t maxN) {
        const json& v = raw(key);
        if (!v.is_array() || v.size() < minN || v.size() > maxN)
            fail(path(key), "expected a list of " + std::to_string(minN) +
                                (minN == maxN ? "" : " to " + std::to_string(maxN)) + " numbers");
        std::vector<double> out;
        for (size_t i = 0; i < v.size(); ++i) {
            const std::string at = path(key) + "[" + std::to_string(i) + "]";
            if (!v[i].is_number()) fail(at, "expected a number");
            const double d = v[i].get<double>();
            if (!(d >= lo && d <= hi)) fail(at, "expected a number in [" + fmt(lo) + ", " + fmt(hi) + "], got " + fmt(d));
            out.push_back(d);
        }
        return out;
    }

    Vec3 vec3(const char* key, double lo, double hi) {
        const auto v = list(key, lo, hi, 3, 3);
        return {v[0], v[1], v[2]};
    }

    Curve curve(const char* key, double xlo, double xhi, double ylo, double yhi) {
        const json& v = raw(key);
        if (!v.is_array() || v.empty()) fail(path(key), "expected a list of [x, y] points");
        std::vector<std::pair<double, double>> pts;
        for (size_t i = 0; i < v.size(); ++i) {
            const std::string at = path(key) + "[" + std::to_string(i) + "]";
            const json& p = v[i];
            if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number())
                fail(at, "expected a point [x, y]");
            const double x = p[0].get<double>(), y = p[1].get<double>();
            if (!(x >= xlo && x <= xhi)) fail(at, "x expected in [" + fmt(xlo) + ", " + fmt(xhi) + "], got " + fmt(x));
            if (!(y >= ylo && y <= yhi)) fail(at, "y expected in [" + fmt(ylo) + ", " + fmt(yhi) + "], got " + fmt(y));
            pts.emplace_back(x, y);
        }
        try {
            return Curve(std::move(pts));
        } catch (const std::invalid_argument& e) {
            fail(path(key), e.what());
        }
    }

    // Descriptive fields every part may carry.
    void meta() {
        for (const char* k : {"type", "name", "description"})
            if (has(k)) str(k);
    }

    void done() const {
        for (auto it = m_j.begin(); it != m_j.end(); ++it)
            if (!m_used.count(it.key())) fail(path(it.key()), "unknown field (typo?)");
    }

private:
    const json& m_j;
    std::string m_where;
    std::set<std::string> m_used;
};

struct Part {
    json data;
    std::string where; // for error messages
};

class PartResolver {
public:
    explicit PartResolver(fs::path root) : m_root(std::move(root)) {}

    Part resolve(const json& value, const std::string& where, const char* type) const {
        Part p;
        if (value.is_string()) {
            p = load(value.get<std::string>(), where);
        } else if (value.is_object() && value.contains("base")) {
            const json& base = value.at("base");
            if (!base.is_string()) fail(where + " > base", "expected a part reference string");
            p = load(base.get<std::string>(), where);
            json overrides = value;
            overrides.erase("base");
            p.data.merge_patch(overrides);
            p.where = where + " (" + base.get<std::string>() + " + overrides)";
        } else if (value.is_object()) {
            p = {value, where};
        } else {
            fail(where, "expected a part reference \"folder/name\" or an object { ... }");
        }

        if (p.data.contains("type")) {
            const json& t = p.data.at("type");
            if (!t.is_string() || t.get<std::string>() != type)
                fail(p.where + " > type", std::string("expected \"") + type + "\" (wrong kind of part here?)");
        } else if (!value.is_object() || value.contains("base")) {
            fail(p.where, "part file has no \"type\" field");
        }
        return p;
    }

private:
    Part load(const std::string& ref, const std::string& where) const {
        if (ref.find("..") != std::string::npos) fail(where, "part references must not contain '..'");
        const fs::path file = m_root / (ref + ".json");
        if (!fs::exists(file)) fail(where, "part \"" + ref + "\" not found (looked for " + file.string() + ")");
        return {parseFile(file, ref + ".json"), ref + ".json"};
    }

    fs::path m_root;
};

// ---------------------------------------------------------------- parts
EngineParams readEngine(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    EngineParams e;
    e.inertia = f.num("inertia_kgm2", 0.01, 5.0);
    e.idleRpm = f.num("idle_rpm", 300, 3000);
    e.redlineRpm = f.num("redline_rpm", 1000, 25000);
    if (e.redlineRpm < e.idleRpm + 1000) fail(f.path("redline_rpm"), "must be at least 1000 above idle_rpm");
    e.torqueCurve = f.curve("torque_curve_rpm_nm", 0, 30000, 0, 5000);
    e.motoringCurve = f.curve("motoring_curve_rpm_nm", 0, 30000, -2000, 0);
    f.done();
    return e;
}

ClutchParams readClutch(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    ClutchParams c;
    c.maxTorque = f.num("max_torque_nm", 10, 20000);
    f.done();
    return c;
}

GearboxParams readGearbox(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    GearboxParams g;
    g.ratios = f.list("ratios", 0.2, 10.0, 1, 12);
    for (size_t i = 1; i < g.ratios.size(); ++i)
        if (!(g.ratios[i] < g.ratios[i - 1])) fail(f.path("ratios"), "each gear must be taller (smaller ratio) than the one before");
    g.reverseRatio = f.num("reverse_ratio", 0.5, 10.0);
    g.shiftTime = f.num("shift_time_s", 0.0, 2.0);
    g.autoUpshiftRpm = f.num("auto_upshift_rpm", 500, 25000);
    g.autoDownshiftRpm = f.num("auto_downshift_rpm", 300, 25000);
    if (g.autoDownshiftRpm >= g.autoUpshiftRpm) fail(f.path("auto_downshift_rpm"), "must be below auto_upshift_rpm");
    g.lightUpshiftRpm = f.num("light_upshift_rpm", 500, 25000);
    g.lightDownshiftRpm = f.num("light_downshift_rpm", 300, 25000);
    if (g.lightDownshiftRpm >= g.lightUpshiftRpm) fail(f.path("light_downshift_rpm"), "must be below light_upshift_rpm");
    g.efficiency = f.num("efficiency", 0.5, 1.0);
    f.done();
    return g;
}

DifferentialParams readDifferential(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    DifferentialParams d;
    const std::string kind = f.choice("kind", {"open", "locked", "clutch_lsd"});
    d.type = kind == "open" ? DiffType::Open : kind == "locked" ? DiffType::Locked : DiffType::ClutchLsd;
    d.finalDrive = f.num("final_drive_ratio", 1.0, 10.0);
    d.efficiency = f.num("efficiency", 0.5, 1.0);
    if (d.type == DiffType::ClutchLsd) { // only an LSD has these; elsewhere they are unknown fields
        d.preloadTorque = f.num("lsd_preload_nm", 0, 5000);
        d.lockRatio = f.num("lsd_lock_ratio", 0, 5);
    }
    f.done();
    return d;
}

TireParams readTire(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    TireParams t;
    t.muLong = f.num("mu_long", 0.1, 3.0);
    t.muLat = f.num("mu_lat", 0.1, 3.0);
    t.peakSlipRatio = f.num("peak_slip_ratio", 0.01, 0.5);
    t.peakSlipAngle = f.num("peak_slip_angle_deg", 1.0, 30.0) * kDeg;
    t.shapeLongC = f.num("shape_long_c", 1.01, 1.99);
    t.shapeLongE = f.num("shape_long_e", -5.0, 0.99);
    t.shapeLatC = f.num("shape_lat_c", 1.01, 1.99);
    t.shapeLatE = f.num("shape_lat_e", -5.0, 0.99);
    t.nominalLoad = f.num("nominal_load_n", 100, 50000);
    t.loadSensitivity = f.num("load_sensitivity", 0.0, 0.5);
    t.relaxLengthLong = f.num("relax_length_long_m", 0.01, 2.0);
    t.relaxLengthLat = f.num("relax_length_lat_m", 0.01, 3.0);
    t.rollingResistance = f.num("rolling_resistance", 0.0, 0.1);
    t.verticalStiffness = f.num("vertical_stiffness_n_per_m", 1e4, 5e6);
    t.verticalDamping = f.num("vertical_damping_n_s_per_m", 0.0, 1e4);
    t.camberThrustRatio = f.num("camber_thrust_ratio", 0.0, 1.0);
    t.pneumaticTrail = f.num("pneumatic_trail_m", 0.0, 0.2);
    // Numerical low-speed aids: optional, sensible defaults.
    t.lowSpeedDampLong = f.num("low_speed_damping_long_s", 0.0, 0.05, t.lowSpeedDampLong);
    t.lowSpeedDampLat = f.num("low_speed_damping_lat_s", 0.0, 0.2, t.lowSpeedDampLat);
    t.lowSpeedFade = f.num("low_speed_fade_m_per_s", 0.5, 20.0, t.lowSpeedFade);
    t.lowSpeedSlipLimit = f.num("low_speed_slip_limit", 1.0, 10.0, t.lowSpeedSlipLimit);
    f.done();
    return t;
}

SuspensionParams readSuspension(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    SuspensionParams s;
    s.restLength = f.num("rest_length_m", 0.05, 1.0);
    s.springRate = f.num("spring_rate_n_per_m", 1000, 1e6);
    s.damperBump = f.num("damper_bump_n_s_per_m", 0, 1e5);
    s.damperRebound = f.num("damper_rebound_n_s_per_m", 0, 1e5);
    s.maxCompression = f.num("max_compression_m", 0.01, 1.0);
    s.bumpStopRate = f.num("bump_stop_rate_n_per_m", 1e3, 1e7);
    s.unsprungMass = f.num("unsprung_mass_kg", 1.0, 500.0);
    s.antiRollBarRate = f.num("anti_roll_bar_n_per_m", 0.0, 1e6);
    s.rollCenterHeight = f.num("roll_center_height_m", -0.5, 1.0);
    s.staticCamber = f.num("static_camber_deg", -10.0, 10.0) * kDeg;
    s.camberGain = f.num("camber_gain_deg_per_m", -200.0, 200.0) * kDeg;
    s.complianceSteer = f.num("compliance_steer_deg_per_kn", -2.0, 2.0) * kDeg / 1000.0;
    f.done();
    return s;
}

struct WheelSpec { double radius, inertia, mass; };
WheelSpec readWheel(const Part& p) {
    Fields f(p.data, p.where);
    f.meta();
    WheelSpec w{};
    w.radius = f.num("radius_m", 0.15, 0.8);
    w.inertia = f.num("spin_inertia_kgm2", 0.1, 20.0);
    w.mass = f.num("mass_kg", 1.0, 200.0);
    f.done();
    return w;
}

void readBrakes(const Part& p, VehicleParams& v) {
    Fields f(p.data, p.where);
    f.meta();
    v.brakeTorqueFront = f.num("front_torque_nm", 0, 20000);
    v.brakeTorqueRear = f.num("rear_torque_nm", 0, 20000);
    v.handbrakeTorque = f.num("handbrake_torque_nm", 0, 20000);
    v.brakeLag = f.num("hydraulic_lag_s", 0.005, 0.5);
    v.abs = f.boolean("abs");
    if (v.abs) v.absTargetSlip = f.num("abs_target_slip", 0.02, 0.3); // only an ABS system has this
    f.done();
}

// ---------------------------------------------------------------- car
VehicleParams readCar(const json& root, const std::string& source, const PartResolver& parts) {
    Fields car(root, source);
    if (car.has("type") && car.str("type") != "car") fail(car.path("type"), "expected \"car\"");
    if (car.has("description")) car.str("description");

    VehicleParams v;
    v.name = car.str("name");

    {
        Fields c(car.raw("chassis"), car.path("chassis"));
        v.mass = c.num("mass_kg", 50, 50000);
        v.bodySize = c.vec3("size_m", 0.5, 20.0);
        if (c.has("inertia_kgm2")) v.inertia = c.vec3("inertia_kgm2", 1.0, 1e6);
        v.wheelbase = c.num("wheelbase_m", 0.5, 10.0);
        v.trackFront = c.num("track_front_m", 0.5, 4.0);
        v.trackRear = c.num("track_rear_m", 0.5, 4.0);
        v.cgToFront = c.num("cg_to_front_axle_m", 0.0, 10.0);
        if (v.cgToFront >= v.wheelbase) fail(c.path("cg_to_front_axle_m"), "must be less than wheelbase_m");
        v.mountHeight = c.num("suspension_mount_height_m", -2.0, 2.0);
        v.dragArea = c.num("drag_area_m2", 0.0, 20.0);
        c.done();
    }
    {
        Fields s(car.raw("steering"), car.path("steering"));
        v.maxSteerAngle = s.num("max_angle_deg", 1.0, 80.0) * kDeg;
        v.ackermann = s.num("ackermann", 0.0, 1.5);
        s.done();
    }

    v.drivetrain.layout = car.choice("drive_layout", {"rwd", "fwd"}) == "rwd" ? DriveLayout::RearWheelDrive
                                                                             : DriveLayout::FrontWheelDrive;
    auto part = [&](const char* key, const char* type) { return parts.resolve(car.raw(key), car.path(key), type); };

    v.drivetrain.engine = readEngine(part("engine", "engine"));
    v.drivetrain.clutch = readClutch(part("clutch", "clutch"));
    v.drivetrain.gearbox = readGearbox(part("gearbox", "gearbox"));
    v.drivetrain.differential = readDifferential(part("differential", "differential"));
    readBrakes(part("brakes", "brakes"), v);
    v.front = readSuspension(part("suspension_front", "suspension"));
    v.rear = readSuspension(part("suspension_rear", "suspension"));
    const WheelSpec wf = readWheel(part("wheel_front", "wheel"));
    const WheelSpec wr = readWheel(part("wheel_rear", "wheel"));
    v.front.wheelRadius = wf.radius;
    v.rear.wheelRadius = wr.radius;
    v.wheelFront.spinInertia = wf.inertia;
    v.wheelRear.spinInertia = wr.inertia;
    v.wheelFront.mass = wf.mass;
    v.wheelRear.mass = wr.mass;
    v.wheelFront.tire = readTire(part("tires_front", "tire"));
    v.wheelRear.tire = readTire(part("tires_rear", "tire"));
    car.done();

    // Checks that span several parts.
    if (v.drivetrain.gearbox.autoUpshiftRpm > v.drivetrain.engine.redlineRpm)
        fail(car.path("gearbox"), "auto_upshift_rpm is above the engine's redline_rpm");
    if (v.drivetrain.clutch.maxTorque < v.drivetrain.engine.torqueCurve.maxY())
        fail(car.path("clutch"), "max_torque_nm is below the engine's peak torque (the clutch would always slip)");
    return v;
}

} // namespace

VehicleParams loadCarFromString(std::string_view text, const fs::path& partsRoot, std::string_view sourceName) {
    const std::string source(sourceName);
    try {
        return readCar(parseText(text, source), source, PartResolver(partsRoot));
    } catch (const json::exception& e) {
        throw LoadError(source + ": " + e.what());
    }
}

VehicleParams loadCar(const fs::path& carFile, const fs::path& partsRoot) {
    const std::string source = carFile.filename().string();
    try {
        return readCar(parseFile(carFile, source), source, PartResolver(partsRoot));
    } catch (const json::exception& e) {
        throw LoadError(source + ": " + e.what());
    }
}

} // namespace drive::load
