// Debug visualizer for the drivecore physics. Intentionally plain: its job is
// to show what the physics is doing (loads, slip, grip use), not to look pretty.
//
// Controls:
//   W / Up     throttle          S / Down   brake
//   A / D      steer             Space      handbrake
//   E / Q      gear up / down    M          automatic <-> manual
//              (automatic: Q at a standstill = Reverse, E = Drive)
//   R          reset car         1..4       kick a corner
//   T          10x slow motion   P          pause
//   C          chase / orbit camera, RMB drag orbit, wheel = zoom
//
// drive_viz [--car data/cars/x.json] [--demo --frames N --screenshot out.png]
//   --demo drives a scripted launch + turn; renders N frames, saves, exits.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <string>

#include "raylib.h"
#include "rlgl.h"

#include "drive/Simulation.h"
#include "drive/Vehicle.h"
#include "drive/load/CarLoader.h"

using namespace drive;

namespace {

Vector3 toRl(const Vec3& v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

void pushBodyTransform(const RigidBody& b) {
    const Mat3 R = Mat3::fromQuat(b.orientation);
    // OpenGL column-major.
    const float m[16] = {
        (float)R.m[0][0], (float)R.m[1][0], (float)R.m[2][0], 0.f,
        (float)R.m[0][1], (float)R.m[1][1], (float)R.m[2][1], 0.f,
        (float)R.m[0][2], (float)R.m[1][2], (float)R.m[2][2], 0.f,
        (float)b.position.x, (float)b.position.y, (float)b.position.z, 1.f,
    };
    rlPushMatrix();
    rlMultMatrixf(m);
}

constexpr const char* kWheelNames[4] = {"FL", "FR", "RL", "RR"};
const Color kWheelColors[4] = {{230, 80, 80, 255}, {80, 170, 255, 255}, {250, 190, 60, 255}, {120, 220, 120, 255}};
const Color kPanel{20, 22, 28, 225};

double approach(double cur, double target, double rateUp, double rateDown, double dt) {
    const double rate = (std::abs(target) > std::abs(cur) && target * cur >= 0.0) ? rateUp : rateDown;
    const double d = target - cur;
    const double step = rate * dt;
    return std::abs(d) <= step ? target : cur + std::copysign(step, d);
}

struct Telemetry {
    static constexpr size_t kSamples = 600;
    std::array<std::deque<float>, 4> compression;
    void push(const Vehicle& car) {
        for (int i = 0; i < 4; ++i) {
            compression[i].push_back(static_cast<float>(car.wheels[i].suspension.state.compression));
            if (compression[i].size() > kSamples) compression[i].pop_front();
        }
    }
};

void drawChart(const Telemetry& t, int x, int y, int w, int h, float maxVal) {
    DrawRectangle(x, y, w, h, kPanel);
    DrawRectangleLines(x, y, w, h, {90, 95, 110, 255});
    DrawText("suspension compression (m)", x + 6, y + 4, 10, LIGHTGRAY);
    DrawText(TextFormat("%.2f", maxVal), x + w - 30, y + 4, 10, GRAY);
    for (int wi = 0; wi < 4; ++wi) {
        const auto& s = t.compression[wi];
        for (size_t i = 1; i < s.size(); ++i) {
            const float x0 = (float)x + (float)(i - 1) / Telemetry::kSamples * (float)w;
            const float x1 = (float)x + (float)i / Telemetry::kSamples * (float)w;
            const float y0 = (float)(y + h) - (s[i - 1] / maxVal) * (float)(h - 16);
            const float y1 = (float)(y + h) - (s[i] / maxVal) * (float)(h - 16);
            DrawLineV({x0, y0}, {x1, y1}, kWheelColors[wi]);
        }
    }
}

// One friction circle per tire, laid out like the car seen from above (nose up).
// Dot = (lateral, longitudinal) force / available grip. Edge = the tire's limit.
void drawFrictionCircles(const Vehicle& car, int x, int y) {
    const int w = 230, h = 250;
    DrawRectangle(x, y, w, h, kPanel);
    DrawText("tire grip use (friction circles)", x + 8, y + 6, 10, LIGHTGRAY);
    const float r = 42.f;
    const Vector2 centers[4] = {{(float)x + 60, (float)y + 75}, {(float)x + 170, (float)y + 75},
                                {(float)x + 60, (float)y + 190}, {(float)x + 170, (float)y + 190}};
    for (int i = 0; i < 4; ++i) {
        const auto& s = car.wheels[i].state;
        const auto& tp = car.wheels[i].tire().params();
        const Vector2 c = centers[i];
        DrawCircleLinesV(c, r, {110, 115, 130, 255});
        DrawCircleLinesV(c, r * 0.5f, {60, 64, 76, 255});
        DrawLineV({c.x - r, c.y}, {c.x + r, c.y}, {60, 64, 76, 255});
        DrawLineV({c.x, c.y - r}, {c.x, c.y + r}, {60, 64, 76, 255});
        float px = 0.f, py = 0.f;
        if (s.Fz > 1.0) {
            const double grip = s.Fz * car.wheels[i].tire().loadFactor(s.Fz);
            px = (float)(-s.Fy / (tp.muLat * grip));  // + Fy is left -> draw left
            py = (float)(-s.Fx / (tp.muLong * grip)); // + Fx forward -> draw up
        }
        const bool sliding = s.usage > 0.97;
        DrawLineV(c, {c.x + px * r, c.y + py * r}, kWheelColors[i]);
        DrawCircleV({c.x + px * r, c.y + py * r}, 5.f, sliding ? RED : kWheelColors[i]);
        DrawText(kWheelNames[i], (int)(c.x - r), (int)(c.y - r - 2), 10, kWheelColors[i]);
        DrawText(TextFormat("%3.0f%%", s.usage * 100.0), (int)(c.x + r - 26), (int)(c.y + r - 4), 10,
                 sliding ? RED : GRAY);
        if (s.locked && std::abs(s.vLong) > 0.3) DrawText("LOCK", (int)c.x - 12, (int)(c.y + r + 2), 10, RED);
        else if (s.slipRatio > tp.peakSlipRatio * 1.5) DrawText("SPIN", (int)c.x - 12, (int)(c.y + r + 2), 10, ORANGE);
    }
}

void drawBar(int x, int y, int w, const char* label, double v, Color col) {
    DrawText(label, x, y, 10, LIGHTGRAY);
    DrawRectangle(x + 52, y + 1, w, 8, {45, 48, 58, 255});
    DrawRectangle(x + 52, y + 1, (int)(w * std::clamp(v, 0.0, 1.0)), 8, col);
}

} // namespace

int main(int argc, char** argv) {
    int autoFrames = 0;
    bool demo = false;
    std::string screenshot;
    std::filesystem::path carFile = std::filesystem::path(DRIVE_DATA_DIR) / "cars" / "sedan_rwd.json";
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) autoFrames = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--screenshot") && i + 1 < argc) screenshot = argv[++i];
        else if (!std::strcmp(argv[i], "--car") && i + 1 < argc) carFile = argv[++i];
        else if (!std::strcmp(argv[i], "--demo")) demo = true;
    }

    VehicleParams params;
    try {
        params = load::loadCar(carFile, std::filesystem::path(DRIVE_DATA_DIR) / "parts");
    } catch (const load::LoadError& e) {
        std::fprintf(stderr, "Could not load car: %s\n", e.what());
        return 1;
    }

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(1280, 720, TextFormat("drivecore - %s", params.name.c_str()));
    SetTargetFPS(60);

    FlatGround ground;
    Vehicle car(params);
    const Vec3 dropPos{0, car.touchdownHeight() + 0.15, 0};
    car.reset(dropPos);

    Simulation sim(1000.0, [&](double dt) { car.step(dt, ground); });
    Telemetry telemetry;

    bool chaseCam = true;
    float camYaw = 0.8f, camPitch = 0.30f, camDist = 9.0f;
    float chaseYaw = 0.f;
    Camera3D cam{};
    cam.up = {0, 1, 0};
    cam.fovy = 55.0f;
    cam.projection = CAMERA_PERSPECTIVE;

    double throttle = 0, brake = 0, steer = 0, hand = 0;
    int frame = 0;
    int lastSteps = 0;
    while (!WindowShouldClose()) {
        const double frameDt = autoFrames > 0 ? 1.0 / 60.0 : std::fmin(GetFrameTime(), 0.25f);
        const double t = frame / 60.0;

        // ---- input (keyboard is digital, so ramp it like a foot / hands would)
        double tThrottle = (IsKeyDown(KEY_W) || IsKeyDown(KEY_UP)) ? 1.0 : 0.0;
        double tBrake = (IsKeyDown(KEY_S) || IsKeyDown(KEY_DOWN)) ? 1.0 : 0.0;
        double tSteer = ((IsKeyDown(KEY_A) || IsKeyDown(KEY_LEFT)) ? 1.0 : 0.0) -
                        ((IsKeyDown(KEY_D) || IsKeyDown(KEY_RIGHT)) ? 1.0 : 0.0);
        double tHand = IsKeyDown(KEY_SPACE) ? 1.0 : 0.0;
        if (demo) { // scripted: full-throttle launch through the gears, then a gentle left-hander
            tThrottle = t < 9.0 ? 1.0 : 0.5;
            tSteer = t < 9.0 ? 0.0 : 0.15;
            tBrake = tHand = 0.0;
        }
        // Keyboard assist only (not physics): less steering lock at speed.
        const double speed = car.forwardSpeed();
        const double steerLimit = 1.0 / (1.0 + std::abs(speed) / 20.0);
        throttle = approach(throttle, tThrottle, 3.0, 6.0, frameDt);
        brake = approach(brake, tBrake, 3.0, 6.0, frameDt);
        hand = approach(hand, tHand, 8.0, 8.0, frameDt);
        steer = approach(steer, tSteer * steerLimit, 1.8, 3.0, frameDt);
        car.inputs.throttle = throttle;
        car.inputs.brake = brake;
        car.inputs.handbrake = hand;
        car.inputs.steer = steer;

        if (IsKeyPressed(KEY_E)) car.inputs.shiftRequest += 1;
        if (IsKeyPressed(KEY_Q)) car.inputs.shiftRequest -= 1;
        if (IsKeyPressed(KEY_M)) car.drivetrain.state.automatic = !car.drivetrain.state.automatic;
        if (IsKeyPressed(KEY_R)) car.reset(dropPos);
        if (IsKeyPressed(KEY_P)) sim.paused = !sim.paused;
        if (IsKeyPressed(KEY_T)) sim.timeScale = (sim.timeScale < 1.0) ? 1.0 : 0.1;
        if (IsKeyPressed(KEY_C)) chaseCam = !chaseCam;
        for (int i = 0; i < 4; ++i) {
            if (IsKeyPressed(KEY_ONE + i)) {
                const Vec3 p = car.body.toWorld(car.wheels[i].suspension.params.mountLocal);
                car.body.applyImpulseAtPoint({0, 1500.0, 0}, p);
            }
        }
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            const Vector2 d = GetMouseDelta();
            camYaw -= d.x * 0.005f;
            camPitch = std::fmin(1.4f, std::fmax(0.05f, camPitch + d.y * 0.005f));
            chaseCam = false;
        }
        camDist = std::fmin(40.f, std::fmax(3.f, camDist - GetMouseWheelMove() * 0.8f));

        // ---- physics (fixed 1 kHz, independent of frame rate)
        lastSteps = sim.advance(frameDt);
        telemetry.push(car);

        // ---- camera
        const Vector3 target = toRl(car.body.position);
        const Vec3 fwd = car.body.toWorldDir({1, 0, 0});
        const float carYaw = (float)std::atan2(fwd.z, fwd.x);
        float d = carYaw + PI - chaseYaw;
        while (d > PI) d -= 2 * PI;
        while (d < -PI) d += 2 * PI;
        chaseYaw += d * std::fmin(1.f, (float)frameDt * 4.f);
        const float yaw = chaseCam ? chaseYaw : camYaw;
        cam.target = {target.x, target.y + 0.4f, target.z};
        cam.position = {target.x + camDist * std::cos(camPitch) * std::cos(yaw),
                        target.y + camDist * std::sin(camPitch),
                        target.z + camDist * std::cos(camPitch) * std::sin(yaw)};

        // ---- draw world
        BeginDrawing();
        ClearBackground({34, 38, 46, 255});
        BeginMode3D(cam);
        DrawPlane({target.x, 0, target.z}, {2000, 2000}, {58, 62, 70, 255});
        rlPushMatrix(); // grid snapped to whole metres so it stays fixed to the world
        rlTranslatef(std::floor(target.x / 10.f) * 10.f, 0.002f, std::floor(target.z / 10.f) * 10.f);
        DrawGrid(160, 1.0f);
        rlPopMatrix();
        for (int i = -20; i <= 20; ++i) // distance markers every 25 m along X
            DrawCube({i * 25.f, 0.4f, -6.f}, 0.2f, 0.8f, 0.2f, {255, 150, 60, 255});

        const auto& P = car.params();
        pushBodyTransform(car.body);
        // Visual shell only (physics uses VehicleParams): ~0.3 m ground clearance,
        // narrower than the track so the wheels stay visible.
        const Vector3 size = toRl(P.bodySize);
        const float shellBottom = -0.20f;
        const float shellH = 0.95f;
        const float shellW = (float)P.trackFront - 0.26f;
        const Vector3 shellC{0, shellBottom + shellH * 0.5f, 0};
        DrawCube(shellC, size.x, shellH, shellW, {170, 180, 195, 200});
        DrawCubeWires(shellC, size.x, shellH, shellW, {40, 44, 52, 255});
        DrawCube({size.x * 0.5f, shellC.y, 0}, 0.08f, 0.25f, shellW * 0.8f, {255, 210, 90, 255}); // nose = +X
        DrawSphere({0, 0, 0}, 0.06f, RED); // centre of mass
        rlPopMatrix();

        for (int i = 0; i < 4; ++i) {
            const auto& w = car.wheels[i];
            const auto& ss = w.suspension.state;
            const Vec3 c = ss.wheelCenterWorld;
            const Vec3 heading = car.body.toWorldDir({std::cos(w.state.steerAngle), 0, -std::sin(w.state.steerAngle)});
            const Vec3 up = w.wheelUpWorld; // leans with camber
            const Vec3 axle = cross(heading, up).normalized();
            const double halfW = 0.11, R = w.radius();
            Color tireCol{30, 30, 34, 255};
            if (w.state.locked && std::abs(w.state.vLong) > 0.3) tireCol = {150, 30, 30, 255};
            DrawCylinderEx(toRl(c - axle * halfW), toRl(c + axle * halfW), (float)R, (float)R, 24, tireCol);
            // spin marker on the outer face
            const double th = w.state.spinAngle;
            const Vec3 face = c + axle * ((i % 2 == 0 ? -1.0 : 1.0) * (halfW + 0.01));
            DrawLine3D(toRl(face), toRl(face + (heading * std::sin(th) + up * std::cos(th)) * (R * 0.9)), RAYWHITE);
            DrawLine3D(toRl(ss.mountWorld), toRl(c), kWheelColors[i]);
            if (ss.contact) {
                // Tire force arrow at the patch: 1 m per 5 kN
                const Vec3 f = w.headingWorld * w.state.Fx - w.rightWorld * w.state.Fy;
                const Vec3 a = ss.contactPoint + Vec3{0, 0.02, 0};
                DrawLine3D(toRl(a), toRl(a + f / 5000.0), kWheelColors[i]);
                DrawSphere(toRl(a + f / 5000.0), 0.04f, kWheelColors[i]);
            }
        }
        EndMode3D();

        // ---- HUD
        const int sw = GetScreenWidth();
        const auto& ds = car.drivetrain.state;
        const auto& ep = car.params().drivetrain.engine;
        DrawRectangle(10, 10, 420, 294, kPanel);
        DrawText(TextFormat("%5.0f km/h", std::abs(speed) * 3.6), 20, 16, 30, RAYWHITE);
        const char* gearText = ds.gear < 0 ? "R" : ds.gear == 0 ? "N" : TextFormat("%d", ds.gear);
        DrawText(gearText, 196, 16, 30, ds.gear < 0 ? ORANGE : ds.shiftTimer > 0.0 ? YELLOW : GREEN);
        DrawText(ds.automatic ? "AUTO" : "MANUAL", 222, 30, 10, GRAY);
        DrawText(TextFormat("physics %.0f Hz | %d steps/frame", sim.hz(), lastSteps), 270, 16, 10, GRAY);
        DrawText(TextFormat("%s%s", sim.timeScale < 1.0 ? "[SLOW-MO 0.1x] " : "", sim.paused ? "[PAUSED]" : ""), 270, 30,
                 10, YELLOW);
        // Tachometer: bar to the rev limiter, red zone above the auto-upshift point.
        const double rpmNow = car.drivetrain.rpm();
        const int tachW = 390;
        const float redFrac = (float)(car.params().drivetrain.gearbox.autoUpshiftRpm / ep.redlineRpm);
        DrawRectangle(20, 54, tachW, 12, {45, 48, 58, 255});
        DrawRectangle(20 + (int)(tachW * redFrac), 54, tachW - (int)(tachW * redFrac), 12, {90, 30, 30, 255});
        DrawRectangle(20, 54, (int)(tachW * std::clamp(rpmNow / ep.redlineRpm, 0.0, 1.0)), 12,
                      ds.limiter ? RED : Color{120, 200, 255, 255});
        DrawText(TextFormat("%5.0f rpm   engine %4.0f Nm   clutch %3.0f%% %s", rpmNow, ds.engineTorque,
                            ds.clutchEngagement * 100.0, ds.clutchLocked ? "locked" : "slipping"),
                 20, 70, 10, LIGHTGRAY);
        drawBar(20, 88, 120, "throttle", throttle, GREEN);
        drawBar(20, 100, 120, "brake", brake, RED);
        if (car.params().abs) DrawText("ABS", 178, 100, 10, car.absActive ? ORANGE : DARKGRAY);
        drawBar(220, 88, 120, "handbrake", hand, ORANGE);
        DrawText(TextFormat("steer %+5.1f deg", car.wheels[FL].state.steerAngle * 180.0 / PI), 220, 100, 10, LIGHTGRAY);
        DrawText("     load N slip%  angle camber  Fx N   Fy N  drive Nm", 20, 120, 10, GRAY);
        for (int i = 0; i < 4; ++i) {
            const auto& s = car.wheels[i].state;
            DrawText(TextFormat("%s  %6.0f %5.1f %6.1f %6.1f %6.0f %6.0f %7.0f", kWheelNames[i], s.Fz,
                                s.slipRatio * 100.0, s.slipAngle * 180.0 / PI, s.camber * 180.0 / PI, s.Fx, s.Fy,
                                s.driveTorque),
                     20, 136 + i * 16, 10, kWheelColors[i]);
        }
        // Front self-aligning torque: what the driver would feel through the steering.
        const double aligning = car.wheels[FL].state.Mz + car.wheels[FR].state.Mz;
        DrawText(TextFormat("body roll %+4.1f deg    steering aligning torque %4.0f Nm", car.rollAngle() * 180.0 / PI,
                            aligning),
                 20, 206, 10, LIGHTGRAY);
        DrawText(params.name.c_str(), 20, 226, 10, LIGHTGRAY);
        DrawText("W/S throttle-brake  A/D steer  SPACE handbrake", 20, 244, 10, GRAY);
        DrawText("E/Q gear up-down (auto: Q stopped = R)  M auto/manual", 20, 258, 10, GRAY);
        DrawText("R reset  1-4 kick  T slow-mo  P pause  C camera", 20, 272, 10, GRAY);

        drawChart(telemetry, sw - 420, 10, 410, 120, 0.25f);
        drawFrictionCircles(car, sw - 240, 140);
        EndDrawing();

        ++frame;
        if (autoFrames > 0 && frame >= autoFrames) {
            if (!screenshot.empty()) TakeScreenshot(screenshot.c_str());
            break;
        }
    }

    CloseWindow();
    return 0;
}
