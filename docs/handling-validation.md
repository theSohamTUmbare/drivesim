# Handling validation

Does the car corner like a real car? Measured, not assumed. Reference sedan:
1400 kg, 50/50 weight split, touring tires, open differential.

## 1. Constant-radius cornering (40 m circle, ISO 4138 style)

The skidpad now records every speed step. Selected points:

| km/h | lateral g | steer (deg) | understeer (deg) | body slip (deg) | front / rear slip angle (deg) |
|---|---|---|---|---|---|
| 14.5 | 0.04 | 4.02 | +0.16 | +1.88 | 0.14 / 0.12 |
| 32.4 | 0.21 | 4.25 | +0.39 | +1.48 | 0.68 / 0.61 |
| 46.5 | 0.43 | 4.72 | +0.86 | +0.92 | 1.51 / 1.32 |
| 57.0 | 0.64 | 5.34 | +1.48 | +0.21 | 2.65 / 2.17 |
| 63.7 | 0.79 | 6.15 | +2.29 | −0.61 | 4.16 / 3.07 |

Understeer = steer minus the geometric (Ackermann) angle, 3.86° here.

- **Understeer gradient: 1.95 deg/g** (fit below 0.4 g). Production cars are about
  2-3 deg/g. A survey of production cars (SAE 840561) averaged 2.6 deg/g for European cars
  ([handling fundamentals, citing SAE 840561](https://www.scribd.com/doc/264095331/Handling-Fundamentals)),
  and practitioners put modern cars at about 2-3 deg/g
  ([Eng-Tips](https://eng-tips.com/threads/understeer-gradient-of-modern-passenger-cars.190555)).
- **Body slip** starts positive at low speed (the rear axle tracks inside), crosses zero
  near 59 km/h, then goes negative. That is the textbook pattern.
- **Limit: 0.79 g, set by traction.** Near 0.8 g the unloaded inside rear tire spins
  (open diff), so the car can't hold speed on the circle. The limited-slip sport pack
  reaches 0.82 g. Real open-diff rear-drive cars behave the same way.

### What was wrong, and the fix: compliance steer

Before this check the car measured **0.24 deg/g**, almost neutral. The bicycle model
predicts exactly 0 for a perfectly rigid 50/50 car on identical tires. Real cars get most of
their understeer from **compliance steer**: rubber bushings let each wheel steer under its
own cornering force. The fronts toe out of the turn and the rears steer with it.

Added as a suspension part property, `compliance_steer_deg_per_kn` (per wheel): 0.25 front,
0.20 rear, about 0.12 and 0.10 deg per kN of axle force. Those match one published vehicle
model ([MDPI Applied Sciences](https://mdpi.com/2076-3417/9/24/5428)); that is a single
model's values, not a survey. Prediction +1.55 deg/g; measured +1.65 deg/g (a test checks
it within 25 %).

A neutral rear-drive car rotates too easily: lift, brake or bump the steering and the tail
moves. That was a large part of why the car felt wrong to drive.

### The skidpad driver

Pure pursuit alone only steers more after the car has drifted wide, so an understeering car
ran 1 m wide (the test's limit) while its tires were only at about 3° of slip angle. The
reported limit was therefore about 10 % too low. An integral correction on the radius error
fixed it; the run now ends for physical reasons (traction).

## 2. Step steer (ISO 7401 style)

Steering ramped at 20°/s at the road wheels, speed held:

| Speed | Steer | Steady | Yaw response time (50 % steer → 90 % yaw) | Yaw overshoot |
|---|---|---|---|---|
| 80 km/h | 1.5° | 0.30 g | 145 ms | 8 % |
| 80 km/h | 3.0° | 0.56 g | 154 ms | 8 % |
| 120 km/h | 1.0° | 0.30 g | 125 ms | 23 % |

The yaw response gets quicker but less damped at higher speed, the expected trend.
Published passenger-car values vary by car and method; these sit in a plausible range, but
no specific reference data has been compared yet.

## 3. Tire friction values

| Property | Ours | Typical road tire (approximate, general literature) |
|---|---|---|
| Peak friction, dry asphalt | 1.05 long / 1.00 lat (at 3.5 kN) | about 0.9-1.1 |
| Locked / peak grip | 0.79 long, 0.89 lat | locked wheels about 0.7-0.8 of peak |
| Peak slip ratio | 12 % | about 8-15 % |
| Peak slip angle | 9° | about 5-9°; ours is at the soft end |
| Cornering stiffness | about 72 kN/rad at 3.4 kN (21 × load) | roughly 15-25 × load per rad |
| Load sensitivity | −10 % per doubling of load | yes, of this order |
| Lateral relaxation length | 0.45 m | about 0.3-0.7 m |
| Rolling resistance | 0.012 | about 0.008-0.015 |
| Pneumatic trail | 35 mm | about 20-50 mm |
| Vertical stiffness | 200 kN/m | about 180-250 kN/m |
| Wet / snow / ice grip | 0.70 / 0.25 / 0.08 of dry | wet about 0.5-0.8; packed snow about 0.2-0.35; ice about 0.05-0.15 |

These ranges are approximate figures from general vehicle-dynamics knowledge, not measured
data for one tire. The next step for full realism is fitting the parameters to a published
tire test (a real Magic Formula data set).

## 4. Not modelled yet (known)

- Weight distribution is 50/50; most real sedans carry 52-60 % on the front.
- No roll steer, no bump steer, no steering-system compliance under aligning torque.
- No aerodynamic lift or downforce (sedans make very little of either).
