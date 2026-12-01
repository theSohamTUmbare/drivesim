# Proving ground

Standard test procedures run by a robot driver, identical for every car
(`proving/src/Proving.cpp`). The `drive_proving` tool runs them all and prints a
side-by-side results sheet ([latest results](proving-results.md)).

```powershell
C:\dev\drivesim-build\proving\Release\drive_proving.exe
C:\dev\drivesim-build\proving\Release\drive_proving.exe data\cars\a.json data\cars\b.json --out report.md
```

All procedures together take about 2 s per car.

## Procedures

| Procedure | How the robot drives it | Result |
|---|---|---|
| Acceleration | standing start, full throttle, automatic gearbox | 0-100 km/h, 80-120 km/h, quarter mile + trap speed |
| Braking, full pedal | 100 km/h in neutral, full pedal in 0.1 s | distance; without ABS the wheels lock |
| Braking, threshold | squeezes until a wheel starts to lock, backs off to 90 % of that pressure and holds, creeping up slowly | distance a skilled driver achieves |
| Skidpad | 40 m radius circle in a fixed gear (2nd), pure-pursuit steering, speed raised 0.25 m/s at a time, each step held 5 s | highest lateral g held within 1 m of the line without spinning or running out of steering |
| Moose test (ISO 3888-2) | 40 m run-up, highest gear above 2000 rpm, throttle released at the start of section 1, coasting through; racing line; 9 attempts per speed (3 look-aheads × 3 swerve timings); speed raised 2 km/h from 50 | highest entry speed with no cone hit and no spin; peak g, sideslip, roll |
| Dyno | engine curve from the part; then full throttle in 4th on the road | peak torque and power at the flywheel; peak power at the tires |

### Robot driver skills

- **Holding a speed:** throttle in proportion to the speed error, brakes when more than 0.5 m/s too fast.
- **Pure pursuit steering:** aims at a point 10 m ahead on the path and steers the arc that reaches it
  (the classic autonomous-vehicle path follower).
- **Threshold braking:** reacts to each wheel's speed versus the road (not the tire's lagging,
  filtered slip). The first version reacted proportionally and fell into a lock-release
  cycle with roughly a 0.5 s period. Past the tire's peak, grip drops, so harder reactions only
  make the swing bigger. "Find the limit, back off, hold" is what skilled drivers do, and it is stable.

## Findings

### Round 1 (no drivetrain losses, no ABS)

1. **Acceleration and cornering matched real cars**, and both cars **understeer** (4.6-5.0°
   of steering where the geometry alone needs 3.9°).
2. **Too quick in a straight line:** quarter mile 16.25 s versus a typical 16.5-17.5 s,
   because the gearbox and differential lost nothing to friction.
3. **Braking fell short of ABS cars:** about 45-47 m versus a typical 36-41 m.
4. **Brake-bias study** (front brakes 3000 Nm, threshold braking):

   | Rear brake torque (Nm) | 1100 | 1400 | 1550 | 1650 | 1800 | 2100 |
   |---|---|---|---|---|---|---|
   | 100-0 km/h (m) | 46.7 | **44.5** | 45.1 | 46.6 | 47.1 | 50.1 |

   Too little rear brake wastes the rear tires; too much locks them first, because braking
   moves weight forward. The best balance was about 1400 Nm.

### Round 2 (fixes: friction losses, ABS, balanced brakes)

The gearbox and differential got `efficiency` (95 % each, about 90 % overall), and a new
brake part `brakes/sedan_road_abs` (ABS, rear 1400 Nm from the study) went on the sport pack.

| | Round 1 | Round 2 | Typical sedan |
|---|---|---|---|
| 0-100 km/h, reference | 8.49 s | **9.34 s** | 8.5-10 s |
| Quarter mile, reference | 16.25 s | **16.86 s** | 16.5-17.5 s |
| Power at the wheels | 102 kW | **92 kW** (81 % of 114) | |
| 100-0 km/h full pedal, sport pack | 42.7 m (locked) | **36.1 m (ABS)** | 36-41 m |
| Skidpad, reference | 0.80 g | 0.78 g | 0.80-0.88 g |

The skidpad dipped slightly: with losses, the driven rear tires need more drive force to hold
speed, which leaves less of their grip budget for cornering. With ABS, the robot driver's
"threshold" technique (39.1 m) is now slower than simply standing on the pedal (36.1 m), as on
real modern cars: ABS works each wheel separately, which one foot can't do.

### Round 3: the moose test (ISO 3888-2 obstacle avoidance)

**Track** (ISO 3888-2:2011 Table 1, from the official sample preview):

| Section | Length (m) | Lane width | Lane offset |
|---|---|---|---|
| 1 | 12 | 1.1 × car width + 0.25 | — |
| 2 | 13.5 | open | — |
| 3 | 11 | car width + 1 | 1 m |
| 4 | 12.5 | open | — |
| 5 | 12 | 1.3 × car width + 0.25, at least 3 m | — |

Total 61 m. Section 4 is 1 m shorter than section 2 to force a hard return. The table gives
lengths, widths and the 1 m offset. **Our reading of the layout**: section 3 lies 1 m beyond
section 1's left edge, and section 5 shares section 1's right edge. The procedure (entry gear,
lift-off point, cones as the pass criterion) is the commonly described method, not text read
from the standard; the preview does not include it. The current edition is 2025; this uses 2011.

**The cones** are checked against all four corners of the car's footprint in sections 1, 3 and 5.

**Results:**

| Car | Passes | First fail | Peak g / sideslip / roll at best |
|---|---|---|---|
| Reference sedan | 66 km/h | 68 km/h, cone in section 3 | 1.01 / 2.6° / 3.5° |
| Sport pack (LSD, stiff front bar) | 64 km/h | 66 km/h, cone in section 3 | 0.98 / 1.4° / 2.8° |
| Sport pack, open diff | 66 km/h | 68 km/h | 1.02 / 1.8° / 2.9° |
| Sport pack, standard front bar | 66 km/h | 68 km/h | 1.00 / 1.6° / 3.1° |

**Lessons:**
- *The first robot driver was the limit, not the car.* It followed lane centres and passed only
  58 km/h, at 0.72-0.79 g, and the grippier sport pack scored *lower*. The racing line (use the
  lane width, aim for the near edge of each lane) plus several attempts per speed, as real test
  drivers get, lifted the result to the car's grip limit (about 1.0 g).
- *Sport parts aren't automatically better.* In a sudden swerve, the limited-slip diff (it
  fights the rear wheels' speed difference) and the stiffer front bar (more understeer) each
  cost this car 2 km/h. Swap either back and it matches the standard car.

### Round 4: realistic understeer (compliance steer)

After adding bushing compliance steer (see [handling-validation.md](handling-validation.md)):
understeer gradient 1.95 deg/g reference and 2.02 sport (real cars about 2-3); skidpad
0.79 g and 0.82 g, now limited by inside-rear wheelspin on the open diff. Moose test:
reference 64 km/h, sport pack 58 km/h. More understeer makes both less eager in a sudden
swerve, and the sport pack's stiff front bar and limited-slip diff add to it, so it loses
more.

## Validation (tests/test_main.cpp)

| Test | Checks |
|---|---|
| acceleration | agrees with the core physics test (8.49 s) |
| braking distance | consistent with its own deceleration, v²/(2·a); dead straight for a symmetric car |
| threshold vs stamp | with good balance, threshold braking stops ≥ 1.5 m shorter and never locks |
| skidpad | lateral g = v²/R; grippier tires score higher; a road car understeers |
| dyno | peak power equals the engine part's own curve; wheel power is 80-100 % of it |
| moose track | lengths, widths, offset and total exactly as ISO 3888-2:2011 Table 1 |
| moose result | a 50 km/h run is clean; the limit is finite and reached near full grip (> 0.85 g) |

## Not yet

- Real reference data for specific cars. The "typical" column is approximate class figures
  for orientation only.
- Electronic brake-force distribution (EBD), traction control, stability control.
