# drivecore — vehicle physics core

An engine-independent C++20 vehicle simulation, built from first principles and
validated against analytic physics before anything is allowed to "feel right".
Rendering engines (a debug view now, Unreal / custom later) sit on top; the core
never depends on them.

## Layout

```
core/            the physics library (no rendering, no engine code)
  include/drive/
    math/        Vec3, Quat, Mat3 (double precision)
    RigidBody.h  6-DOF rigid body, symplectic Euler + gyroscopic term
    Ground.h     raycast ground interface (flat plane today, terrain later)
    Suspension.h raycast spring / damper / bump-stop corner
    Vehicle.h    body + 4 corners
    Simulation.h fixed-timestep driver (1 kHz), decoupled from frame rate
tests/           physics validation (free fall, momentum/energy conservation,
                 static sag = Hooke's law, heave frequency = sqrt(4k/m)/2π, ...)
viz/             raylib debug visualizer (loads, travel, live telemetry chart)
```

## Conventions

Right-handed, SI units. **+X forward, +Y up, +Z right.** `RigidBody::position`
is the centre of mass. Angular velocity is world-space.

## Build (Windows, Visual Studio 2022)

Requires the **"Desktop development with C++"** workload in Visual Studio
Installer. The first configure downloads raylib 5.5 from GitHub.

Keep the build folder outside OneDrive so it doesn't sync gigabytes of objects:

```powershell
cmake -S . -B C:\dev\drivesim-build -G "Visual Studio 17 2022" -A x64
cmake --build C:\dev\drivesim-build --config Release
ctest --test-dir C:\dev\drivesim-build -C Release --output-on-failure
C:\dev\drivesim-build\viz\Release\drive_viz.exe
```

## Visualizer controls

| Key | Action |
|---|---|
| R | drop the car again from 1.5 m |
| 1–4 | kick a corner upward (FL, FR, RL, RR) |
| T | toggle 10× slow motion |
| P | pause |
| Right mouse drag / wheel | orbit / zoom |

No tires yet, so the car only bounces in place: that's the point of this stage.

## Roadmap

1. ~~Rigid body + integrator~~ ✅
2. ~~Raycast suspension (spring, bump/rebound damping, bump stop)~~ ✅
3. Wheel bodies: unsprung mass, wheel spin inertia, anti-roll bars
4. Tire model: slip ratio / slip angle → brush model → Pacejka MF with combined slip, relaxation length
5. Drivetrain: torque map → clutch → gearbox → differential (open / LSD) → wheels
6. Aero, brakes, steering geometry (Ackermann, caster, camber)
7. Validation suite against real data (0–100, braking distance, skidpad g)
8. Heightfield terrain + road surfaces with per-surface grip
9. R&D: soft-body node-beam chassis
