# Brakes and ABS

`core/src/Brakes.cpp`. The brake system is built like a real one: hydraulics,
then an ABS controller that only knows what real sensors tell it.

## Hydraulics

Brake pressure follows the pedal with a first-order lag (`hydraulic_lag_s`,
0.06 s): 63 % of a sudden pedal input after 60 ms (tested). Brake torque per wheel =
pressure × the part's front or rear torque. The handbrake is mechanical and bypasses
the ABS.

## ABS (brake part `"abs": true`)

| Real-system feature | How it's modelled |
|---|---|
| **Sensors only**, no "true" car speed | The four wheel speeds plus a longitudinal accelerometer (standard with stability control). The car speed is estimated by integrating the accelerometer, corrected up whenever a wheel spins faster than the estimate. |
| **Dump / hold / reapply** cycle per wheel | Dump when slip passes the target (10 %), or when the wheel decelerates 1 g faster than the car; hold while it spins back up; reapply when recovered. |
| **Pressure memory** | Each channel remembers the pressure at which its wheel began to lock. It reapplies quickly to 85 % of that, then creeps up, so the tire hovers near its peak. |
| **Limited release steps** | A dump releases at most to 60 % of the lock pressure, then holds, so slow-recovering wheels on slippery roads don't lose all their braking. |
| **Select-low rear axle** | Both rear wheels follow the one with less grip, keeping sideways grip at the back. |
| **Yaw-moment build-up delay** | On the front axle, the grippier side may only gain pressure over the other side gradually (~1.5 s), so a split-grip stop doesn't twist the car faster than a driver can counter-steer. |
| **EBD** | Before the ABS cuts in, rear pressure is held whenever the rears slip more than the fronts, so the rears never lock first. |
| **Hand-over at walking pace** | Below 1.5 m/s the ABS stops modulating and the wheels may stop. |

Rates scale with the remembered lock pressure, so a cycle behaves alike on dry asphalt
and on snow.

## How we got here (measured)

| Version | Pulses/s | Slip held | 100→10 km/h dry | Problem |
|---|---|---|---|---|
| First ABS (read the car's true speed) | 36-95 | 8-10 % | 38.4 m | cheated; pulsed far too fast |
| Sensors only, fastest-wheel estimate | 21-26 | 10-45 % | 43.1 m | on wet and snow all wheels slip together, so the estimate fell too fast |
| + accelerometer | 24-29 | 2-4 % | 52.0 m | judged wheel deceleration against a fixed 1.5 g instead of the car's own |
| + relative deceleration | 21-26 | 3-4 % | 42.9 m | dumped all pressure every cycle |
| + pressure memory, limited steps, scaled rates | **5-10** | **6-8 %** | **40.6 m** | real-ABS behaviour |

## Results (tested)

| Check | Result | Real ABS |
|---|---|---|
| Pulse rate, dry | 10.4 per s | about 5-15 per s |
| Mean slip held | 6.5 % | near the tire's peak |
| 100→10 km/h, dry / wet / snow | 41.2 / 57.6 / 156.3 m | scales with 1 / grip |
| 100→0 km/h, modern sedan | 42.1 m | 36-41 m (our tires are a little conservative) |
| Locked (no ABS) / human threshold / ABS | 47.5 / 50.4 / 42.1 m | ABS beats both, which is why it is mandatory |
| Full braking + steering at 80 km/h | turns 33° in 1.5 s (locked: 2°) | ABS keeps the car steerable |
| Split grip (one side on ice) at 80 km/h, driver correcting | 1.3° yaw, 0.3 m drift, ≤ 2.7° steering | controllable (cf. R13-H) |

**Cars:** the *reference sedan* has no ABS (bare physics, for the validation tests). The
*modern sedan* (the default car to drive) is the same car with `brakes/sedan_road_abs`
(ABS, EBD, balanced 1400 Nm rear). ABS on new cars has been mandatory in the EU since 2004.

## Keyboard input (visualizer, an input aid)

Keys are progressive: the longer you hold, the further the pedal or wheel goes.
- **Brake:** 25 % at once (pads on), then +1.0 per s, full after about 0.75 s.
- **Throttle:** 20 % at once, then +1.2 per s.
- **Steering:** 12°/s at the road wheels at first for small corrections, rising to 40°/s
  after 0.5 s held, capped by the grip-based limit.

A tap is gentle; holding is firm.
