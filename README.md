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
    Ground.h     ground interface + road surfaces (grip, rolling resistance)
    Heightfield.h terrain grid: heights, surfaces, weather, exact raycasts
    Suspension.h quarter-car corner: wheel mass, tire spring, damper, bump stop, ARB, roll centre
    Tire.h       Pacejka Magic Formula, combined slip, load sensitivity
    Wheel.h      wheel spin, contact-patch deflection (relaxation length)
    Brakes.h     brake hydraulics + real-architecture ABS (sensors only, select-low, EBD)
    Drivetrain.h engine, clutch, gearbox, differential; one constraint solver for all spinning parts
    Vehicle.h    body + 4 wheels + drivetrain, Ackermann steering, brakes, drag
    Simulation.h fixed-timestep driver (1 kHz), decoupled from frame rate
loader/          reads car + part files into the core's structs (strict, unit-checked)
world/           generated worlds: hills + a graded winding road with hump, pothole, rough patch
proving/         proving ground: robot-driven test procedures + drive_proving report tool
data/            cars/ and parts/: every car is a file that lists its parts
tests/           validation: 59 tests against analytic results and the part files
viz/             raylib debug visualizer: drivable, gears, rpm, friction circles, telemetry
docs/            model write-ups: tire-model.md, parts-and-drivetrain.md, suspension.md, proving-ground.md, terrain-and-roads.md, handling-validation.md, brakes-and-abs.md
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
| W / ↑ | throttle |
| S / ↓ | brake (no ABS: full brake locks the wheels) |
| A / D | steer |
| Space | handbrake |
| E / Q | gear up / down (automatic: at a standstill Q = Reverse, E = Drive) |
| M | automatic ↔ manual shifting |
| G | weather: dry → wet → snow |
| O | autopilot (follows the road) |
| R | reset the car |
| 1–4 | kick a corner upward (FL, FR, RL, RR) |
| T | toggle 10× slow motion |
| P | pause |
| C | chase / orbit camera |
| Right mouse drag / wheel | orbit / zoom |

The friction circles (right side) show each tire's grip use; the dot turns red
when that tire is sliding.

The visualizer starts on the generated road (`--world flat` for the test pad), in the
*modern sedan* (with ABS). Keys are progressive: a tap is gentle, holding builds up.

Drive a different car: `drive_viz.exe --car data\cars\sedan_rwd_sport.json`.
Make your own by copying a car file and swapping or overriding parts
(see [docs/parts-and-drivetrain.md](docs/parts-and-drivetrain.md)).

## Roadmap

1. ~~Rigid body + integrator~~ ✅
2. ~~Raycast suspension (spring, bump/rebound damping, bump stop)~~ ✅
3. ~~Tire model: Pacejka MF, combined slip, load sensitivity, relaxation length~~ ✅
4. ~~Wheel spin dynamics, Ackermann steering, brakes, rolling resistance, drag~~ ✅
5. ~~Parts as data files + strict loader~~ ✅
6. ~~Drivetrain: torque curve → clutch → gearbox → differential (open / LSD / locked), auto gearbox~~ ✅
7. ~~Unsprung mass + tire vertical stiffness, anti-roll bars, roll centres, camber, aligning torque~~ ✅
8. ~~Proving ground: acceleration, braking, skidpad, dyno, moose test (ISO 3888-2)~~ ✅
9. ~~Drivetrain losses, ABS + brake balance as parts~~ ✅ (next: real-car reference data)
10. ~~Heightfield terrain + road surfaces with per-surface grip, weather~~ ✅
11. Engine designer: bore, stroke, cams → torque curve; fuel consumption
12. R&D: soft-body node-beam chassis
