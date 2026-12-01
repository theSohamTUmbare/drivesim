// Debug visualizer for the drivecore physics. Intentionally plain: its job is
// to show what the physics is doing (forces, travel, loads), not to look pretty.
//
// Controls:
//   R        drop the car again from 1.5 m
//   1..4     kick a corner upward (FL, FR, RL, RR)
//   T        toggle 10x slow motion
//   P        pause / resume
//   RMB drag orbit camera, wheel = zoom
//
// Automation: drive_viz --frames N --screenshot out.png  (renders N frames, saves, exits)

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>

#include "raylib.h"
#include "rlgl.h"

#include "drive/Simulation.h"
#include "drive/Vehicle.h"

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

struct Telemetry {
    static constexpr size_t kSamples = 600;
    std::array<std::deque<float>, 4> compression;
    void push(const Vehicle& car) {
        for (int i = 0; i < 4; ++i) {
            compression[i].push_back(static_cast<float>(car.wheels[i].state.compression));
            if (compression[i].size() > kSamples) compression[i].pop_front();
        }
    }
};

void drawChart(const Telemetry& t, int x, int y, int w, int h, float maxVal) {
    DrawRectangle(x, y, w, h, {20, 22, 28, 220});
    DrawRectangleLines(x, y, w, h, {90, 95, 110, 255});
    DrawText("suspension compression (m)", x + 6, y + 4, 10, LIGHTGRAY);
    DrawText(TextFormat("%.2f", maxVal), x + w - 30, y + 4, 10, GRAY);
    DrawText("0", x + w - 12, y + h - 14, 10, GRAY);
    for (int wi = 0; wi < 4; ++wi) {
        const auto& s = t.compression[wi];
        for (size_t i = 1; i < s.size(); ++i) {
            const float x0 = x + (float)(i - 1) / Telemetry::kSamples * w;
            const float x1 = x + (float)i / Telemetry::kSamples * w;
            const float y0 = y + h - (s[i - 1] / maxVal) * (h - 16);
            const float y1 = y + h - (s[i] / maxVal) * (h - 16);
            DrawLineV({x0, y0}, {x1, y1}, kWheelColors[wi]);
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    int autoFrames = 0;
    std::string screenshot;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) autoFrames = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--screenshot") && i + 1 < argc) screenshot = argv[++i];
    }

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(1280, 720, "drivecore - physics debug view");
    SetTargetFPS(60);

    FlatGround ground;
    Vehicle car;
    const Vec3 dropPos{0, 1.5, 0};
    car.reset(dropPos);

    Simulation sim(1000.0, [&](double dt) { car.step(dt, ground); });
    Telemetry telemetry;

    float camYaw = 0.8f, camPitch = 0.35f, camDist = 9.0f;
    Camera3D cam{};
    cam.up = {0, 1, 0};
    cam.fovy = 50.0f;
    cam.projection = CAMERA_PERSPECTIVE;

    int frame = 0;
    int lastSteps = 0;
    while (!WindowShouldClose()) {
        // ---- input
        if (IsKeyPressed(KEY_R)) car.reset(dropPos);
        if (IsKeyPressed(KEY_P)) sim.paused = !sim.paused;
        if (IsKeyPressed(KEY_T)) sim.timeScale = (sim.timeScale < 1.0) ? 1.0 : 0.1;
        for (int i = 0; i < 4; ++i) {
            if (IsKeyPressed(KEY_ONE + i)) {
                const Vec3 p = car.body.toWorld(car.wheels[i].params.mountLocal);
                car.body.applyImpulseAtPoint({0, 1500.0, 0}, p);
            }
        }
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            const Vector2 d = GetMouseDelta();
            camYaw -= d.x * 0.005f;
            camPitch = std::fmin(1.4f, std::fmax(0.05f, camPitch + d.y * 0.005f));
        }
        camDist = std::fmin(40.f, std::fmax(3.f, camDist - GetMouseWheelMove() * 0.8f));

        // ---- physics (fixed 1 kHz, independent of frame rate)
        const double frameDt = autoFrames > 0 ? 1.0 / 60.0 : std::fmin(GetFrameTime(), 0.25f);
        lastSteps = sim.advance(frameDt);
        telemetry.push(car);

        // ---- camera follows the CoM
        const Vector3 target = toRl(car.body.position);
        cam.target = target;
        cam.position = {target.x + camDist * std::cos(camPitch) * std::cos(camYaw),
                        target.y + camDist * std::sin(camPitch),
                        target.z + camDist * std::cos(camPitch) * std::sin(camYaw)};

        // ---- draw
        BeginDrawing();
        ClearBackground({34, 38, 46, 255});
        BeginMode3D(cam);
        DrawPlane({0, 0, 0}, {200, 200}, {58, 62, 70, 255});
        DrawGrid(100, 1.0f);

        const auto& P = car.params();
        pushBodyTransform(car.body);
        // Visual shell only: sits above the suspension mounts so the wheels stay visible.
        // (Inertia still comes from VehicleParams::bodySize.)
        const Vector3 size = toRl(P.bodySize);
        const float shellBottom = (float)P.mountHeight + 0.05f;
        const float shellH = size.y * 0.75f;
        const Vector3 shellC{0, shellBottom + shellH * 0.5f, 0};
        DrawCube(shellC, size.x, shellH, size.z, {170, 180, 195, 200});
        DrawCubeWires(shellC, size.x, shellH, size.z, {40, 44, 52, 255});
        DrawCube({size.x * 0.5f, shellC.y, 0}, 0.08f, 0.25f, size.z * 0.8f, {255, 210, 90, 255}); // nose = +X
        DrawSphere({0, 0, 0}, 0.06f, RED); // centre of mass
        rlPopMatrix();

        const Vec3 axle = car.body.toWorldDir({0, 0, 1});
        for (int i = 0; i < 4; ++i) {
            const auto& w = car.wheels[i];
            const Vec3 c = w.state.wheelCenterWorld;
            const double halfW = 0.11;
            DrawCylinderEx(toRl(c - axle * halfW), toRl(c + axle * halfW), (float)w.params.wheelRadius,
                           (float)w.params.wheelRadius, 20, {30, 30, 34, 255});
            DrawLine3D(toRl(w.state.mountWorld), toRl(c), kWheelColors[i]);
            if (w.state.contact) {
                // Load arrow: 1 m per 5 kN
                const Vec3 a = w.state.contactPoint;
                DrawLine3D(toRl(a), toRl(a + Vec3{0, w.state.force / 5000.0, 0}), kWheelColors[i]);
            }
        }
        EndMode3D();

        // ---- HUD
        DrawRectangle(10, 10, 330, 168, {20, 22, 28, 220});
        DrawText(TextFormat("physics %.0f Hz  |  %d steps/frame  |  t = %.2f s", sim.hz(), lastSteps, sim.simTime()),
                 20, 18, 10, RAYWHITE);
        DrawText(TextFormat("CoM height %.3f m   |v| %.3f m/s", car.body.position.y, car.body.linearVelocity.length()),
                 20, 36, 10, LIGHTGRAY);
        double total = 0;
        for (int i = 0; i < 4; ++i) {
            const auto& s = car.wheels[i].state;
            total += s.force;
            DrawText(TextFormat("%s  load %6.0f N   travel %5.1f mm  %s", kWheelNames[i], s.force,
                                s.compression * 1000.0, s.contact ? "" : "(air)"),
                     20, 56 + i * 16, 10, kWheelColors[i]);
        }
        DrawText(TextFormat("total %.0f N  (weight %.0f N)", total, car.body.mass() * 9.81), 20, 124, 10, LIGHTGRAY);
        DrawText(TextFormat("%s%s", sim.timeScale < 1.0 ? "[SLOW-MO 0.1x] " : "", sim.paused ? "[PAUSED]" : ""),
                 20, 142, 10, YELLOW);
        DrawText("R drop  1-4 kick corner  T slow-mo  P pause  RMB orbit", 20, 158, 10, GRAY);

        drawChart(telemetry, GetScreenWidth() - 420, 10, 410, 150, 0.25f);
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
