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
| Braking, stamp | 100 km/h in neutral, full pedal in 0.1 s | distance; without ABS the wheels lock |
| Braking, threshold | squeezes until a wheel starts to lock, backs off to 90 % of that pressure and holds, creeping up slowly | distance a skilled driver achieves |
| Skidpad | 40 m radius circle, pure-pursuit steering, speed raised 0.25 m/s at a time, each step held 5 s | highest lateral g held within 1 m of the line without spinning or running out of steering |
| Dyno | engine curve from the part; then full throttle in 4th on the road | peak torque and power at the flywheel; peak power at the tires |

### Robot driver skills

- **Holding a speed:** throttle in proportion to the speed error, brakes when more than 0.5 m/s too fast.
- **Pure pursuit steering:** aims at a point 10 m ahead on the path and steers the arc that reaches it
  (the classic autonomous-vehicle path follower).
- **Threshold braking:** reacts to each wheel's speed versus the road (not the tire's lagging,
  filtered slip). The first version reacted proportionally and fell into a lock-release
  cycle with roughly a 0.5 s period. Past the tire's peak, grip drops, so harder reactions only
  make the swing bigger. "Find the limit, back off, hold" is what skilled drivers do, and it is stable.

## Findings so far

1. **Acceleration and cornering match real cars.** 0-100 km/h in 8.49 s (typical 8.5-10 s);
   skidpad 0.80 g reference, 0.85 g sport pack (typical 0.80-0.88 g). Both cars
   **understeer**: they need 4.6-5.0° of steering where the geometry alone needs 3.9°.
2. **The car is slightly too quick in a straight line:** quarter mile 16.25 s versus a typical
   16.5-17.5 s. The gearbox and differential have no friction losses yet; real ones lose about
   10-15 %. *Next:* drivetrain efficiency.
3. **Braking falls short of real ABS-equipped cars:** about 45-47 m versus a typical 36-41 m.
   Contributing causes:
   - There is **no ABS**. One pedal can't hold all four tires at their own peaks; ABS
     modulates each wheel separately.
   - The **brake balance** is off (see the study below).
   - Tire braking grip may be on the low side (peak μ 1.05, with load sensitivity on the
     loaded front tires). To be checked against real tire data.
4. **Brake-bias study** (reference sedan, front brakes 3000 Nm, threshold braking):

   | Rear brake torque (Nm) | 1100 | 1400 | 1550 | 1650 | 1800 (current) | 2100 |
   |---|---|---|---|---|---|---|
   | 100-0 km/h (m) | 46.7 | **44.5** | 45.1 | 46.6 | 47.1 | 50.1 |

   Too little rear brake wastes the rear tires (the fronts limit). Too much locks the rears
   first, because braking moves weight forward and lightens them. The best balance, about
   1400 Nm, is 2.6 m shorter than the current setting. This came from the physics alone and is
   the same trade-off brake engineers tune with proportioning valves and electronic brake-force
   distribution.

## Validation (tests/test_main.cpp)

| Test | Checks |
|---|---|
| acceleration | agrees with the core physics test (8.49 s) |
| braking distance | consistent with its own deceleration, v²/(2·a); dead straight for a symmetric car |
| threshold vs stamp | with good balance, threshold braking stops ≥ 1.5 m shorter and never locks |
| skidpad | lateral g = v²/R; grippier tires score higher; a road car understeers |
| dyno | peak power equals the engine part's own curve; wheel power is 80-100 % of it |

## Not yet

- **Lane change ("moose test").** It needs the published cone layout, modelled faithfully
  rather than from memory.
- Real reference data for specific cars. The "typical" column is approximate class figures
  for orientation only.
- ABS and brake-force distribution as parts.
