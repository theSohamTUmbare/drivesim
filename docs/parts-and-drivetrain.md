# Parts and drivetrain

How a car is described as parts (`data/`), how the loader reads them
(`loader/`), and how engine power reaches the road (`core/src/Drivetrain.cpp`).

## 1. Cars are files made of parts

```
data/
  cars/sedan_rwd.json            a car = chassis + steering + a list of parts
  cars/sedan_rwd_sport.json      same car, different diff, overridden springs/tires
  parts/engines/i4_2l_na.json    one part per file, grouped by kind
  parts/gearboxes/6mt_road.json
  ...
```

A car names each part in one of three ways:

| Form | Example | Use |
|---|---|---|
| reference | `"engine": "engines/i4_2l_na"` | use a part file as is |
| inline | `"clutch": { "type": "clutch", "max_torque_nm": 400 }` | a one-off part |
| base + overrides | `"tires_rear": { "base": "tires/touring_road", "mu_lat": 1.10 }` | tune a part without copying it |

Rules the loader enforces (`loader/src/CarLoader.cpp`):

- **Units in every field name:** `spring_rate_n_per_m`, `max_angle_deg`, `inertia_kgm2`.
  Angles are degrees in files and radians in the physics.
- **Every physical field is required** and **range-checked**.
- **Unknown fields are errors.** A typo is never silently ignored.
- **Each part declares its `type`**, so an engine can't be plugged in as a clutch.
- **Checks across parts:** the upshift point must be below the redline, and the clutch
  must hold the engine's peak torque.

Errors name the file, part and field:

```
test.json > tires_rear (tires/touring_road + overrides) > mu_lat: expected a number in [0.1, 3], got 30
```

Part kinds and their fields: see the files in `data/parts/`. Each one is a complete,
commented-by-name example.

## 2. The drivetrain

```
engine ──clutch── gearbox ── final drive ── differential ──┬── left wheel
 (torque curve)  (friction)   (ratio)        (open/LSD/     └── right wheel
                                              locked)
```

**Engine.** A full-throttle torque curve (what a dyno measures) and a
closed-throttle *motoring* curve (engine braking). Torque at partial throttle
blends the two. Also included: idle control, a rev limiter with 150 rpm hysteresis,
and crank and flywheel inertia. An engine designer (bore, stroke, cams) will later
*generate* these curves; the physics underneath stays the same.

**Clutch.** A friction coupling that can carry up to `max_torque_nm × engagement`.

**Gearbox and final drive.** The total ratio G multiplies torque and divides speed:
1st gear 3.36 × 3.90 = 13.1, 6th gear 0.69 × 3.90 = 2.7.

**Differential.**
- **Open:** equal torque to both wheels, any speed difference.
- **Locked:** equal speeds.
- **Clutch LSD:** resists the speed difference with `preload + lock_ratio × input torque`.

### One solver for everything that spins

Engine, four wheels, brakes, clutch and diff are solved together with a
**sequential-impulse constraint solver**, the method rigid-body physics engines use.
Each connection is a velocity rule with a torque budget:

| Rule | Velocity rule | Torque budget |
|---|---|---|
| brake + rolling resistance (each wheel) | ω_wheel → 0 | brake torque + Crr·Fz·R |
| clutch + gearbox + open diff | ω_engine = G · (ω_L + ω_R) / 2 | engagement × clutch capacity |
| locked diff | ω_L = ω_R | unlimited |
| clutch LSD | ω_L = ω_R | preload + lock_ratio × input torque |

The solver iterates over the rules (16 Gauss-Seidel passes) and clamps each one's
accumulated impulse to its budget. While the budget holds, the parts move rigidly
together. When the rule needs more than its budget, the part **slips**. One mechanism
gives slipping clutches, locking brakes and limited-slip diffs, and it is stable in
every gear at every speed. Splitting the clutch rule equally between both wheels is
exactly an open diff's equal torque split.

Order of one 1 ms step: tire forces (from current wheel speeds) → free
integration of each part's own torques → constraint solve → write back.

### Driver aids (not physics)

*Fixed after a road-driving bug hunt (see "Lessons" below).*

Keyboard players have no clutch pedal, so two aids operate the real parts:

- **Auto clutch:** bites progressively as revs rise (higher throttle means a higher
  launch rpm), locks once synchronised, and opens before the engine would stall.
- **Automatic shifting:** upshifts at `auto_upshift_rpm`, downshifts below
  `auto_downshift_rpm`, and switches between D and R at a standstill. Throttle is cut
  and the clutch opened during the `shift_time_s` of each shift.

- **Shift schedule:** shift points blend with a smoothed throttle, from
  `light_upshift_rpm` / `light_downshift_rpm` (gentle) to `auto_upshift_rpm` /
  `auto_downshift_rpm` (flat out), like a real automatic's schedule.
- Downshifts are judged on the **car's road speed** (not the driven wheels, which can be
  locked or spinning) and never into a gear that would exceed the upshift point.
- Each gear is **held at least 1 s**, so wheelspin can't make the gearbox hunt.
- **Rev-matching:** during a shift the actuator blips the engine to the new gear's road
  speed (capped below the redline), so the clutch doesn't jerk the driven wheels.
- The auto clutch only locks **above idle**. At a standstill, a stalled engine and locked
  wheels both read 0, which must never count as synchronised.

Manual mode (`M` in the visualizer) shifts on request with **no restriction**: any
gear at any speed (the "no protections" rule). The auto clutch still works the pedal.

### Lessons: why the car kept spinning on the road

Replaying the autopilot headless showed a chain of real-world mechanisms, each made worse
by a bug or a bad default:

1. Braking in the wet, the **rear-biased brakes** (1800 Nm) locked the rears first. The
   reference sedan now uses the balanced 1400 Nm from the brake study.
2. With the rears locked, the automatic read their speed as the car's and **downshifted to
   1st at 66 km/h**, which needs 7,170 rpm against a 6,800 rpm redline. Re-engaging dragged
   the rear wheels to a full lock and the car spun. Fixed: downshifts use road speed and
   never over-rev.
3. On snow, the auto clutch **re-locked at 0 rpm** with the wheels locked, stalling the
   engine. Fixed: lock only above idle.
4. On snow, the gearbox stayed in **1st at 50 km/h** (it only upshifted at 6,300 rpm), and
   engine braking in 1st dragged the rear tires past their peak: lift-off oversteer. Fixed:
   throttle-dependent shift schedule.
5. Real physics, kept: flooring a rear-drive car on snow spins the rear (the friction
   ellipse leaves no grip for turning), and an 8 % snowy hill is at the limit of what two
   driven touring tires can climb. The robot driver now has a skilled driver's feel: it
   eases off for wheelspin, for wheel lock, and when the driven tires near their grip
   budget.

## Friction losses and ABS

- **Losses:** `efficiency` on the gearbox (0.95) and differential (0.95). The lost share of the
  torque being transmitted acts as friction on the driven wheels, always opposing rotation, so
  it costs power when driving and adds to engine braking when coasting. Test: acceleration
  matches Newton's law with η·T·G/R.
- **ABS**: see [brakes-and-abs.md](brakes-and-abs.md).

## 3. Validation (tests/test_main.cpp)

| Test | Checks against |
|---|---|
| acceleration through the gears | a = (T·G/R − Crr·m·g) / (m + 4·I_w/R² + I_e·G²/R²) |
| engine braking | motoring torque × G / R over the same effective mass |
| 1st-gear top speed | redline ÷ G × R (rev limiter) |
| automatic gearbox | reaches ≥ 4th, never over-revs or bogs; 0–100 km/h in 6–12 s (measured 8.49 s) |
| open vs locked diff in a turn | outer/inner = (R + t/2)/(R − t/2) for open; 1 for locked |
| reference car file | loads to exactly the C++ reference car |
| overrides | change only the named fields |
| file mistakes | typo, unknown field, out of range, missing part, wrong part kind |

The extra mass from the I_e·G²/R² term is why low gears feel weaker than torque
numbers suggest. In 1st gear, the sedan's spinning engine adds the equivalent of about
300 kg to the car.

## Known simplifications (next steps)

- No gearbox or driveshaft inertia. (Friction losses: see below.)
- No torque converter (automatic means an automated manual with an auto clutch).
- FWD / RWD only; AWD needs a centre differential (one more solver rule).
- The engine can't stall yet (the auto clutch prevents it); no fuel consumption yet.
