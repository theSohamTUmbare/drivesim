# Tire & wheel model

How `Tire.cpp` and `Wheel.cpp` turn a spinning wheel on a road into forces.
Written to be readable without a vehicle-dynamics background.

## 1. Tires grip by slipping

The contact patch (palm-sized) is elastic rubber. To push the car, the rubber
must be stretched, which means the tire moves slightly differently from the road:

| Quantity | Definition | Meaning |
|---|---|---|
| **slip ratio** κ | (ωR − Vx) / \|Vx\| | + = spinning faster than the road (driving), −1 = locked |
| **slip angle** α | atan(−Vy / \|Vx\|) | angle between where the wheel points and where it travels |

Force rises with slip to a **peak** (κ ≈ 12 %, α ≈ 9° for a road tire), then
falls as the rubber starts sliding. That fall is why locked wheels stop worse
than ABS, and why a car snaps into a spin once the rear passes its peak.

## 2. The Magic Formula (Pacejka)

```
y(s) = sin( C · atan( B·s − E·(B·s − atan(B·s)) ) )
```

We normalise it so `s = 1` is exactly the peak and `y = 1` is the peak force:

- **C** sets the sliding grip: far past the peak, y → sin(C·π/2).
  C = 1.5 → locked-wheel grip ≈ 79 % of peak; C = 1.35 lateral → ≈ 89 %.
- **E** rounds or sharpens the peak.
- **B** is solved by bisection so the peak lands on s = 1.

So tires are described in human terms ("peaks at 12 % slip, locks at 79 %")
and the maths follows. All parameters live in `TireParams`.

## 3. Combined slip: the friction ellipse

A tire has one grip budget shared between longitudinal (brake/drive) and
lateral (corner) force. We normalise each slip by its own peak:

```
sx = κ / κ_peak        sy = tan α / tan α_peak        s = √(sx² + sy²)
Fx = μx·Fz' · fx(s) · sx/s        Fy = μy·Fz' · fy(s) · sy/s
```

`s = 1` means "at the limit" in *any* direction. Braking mid-corner therefore
steals cornering force. A test checks the ellipse is never exceeded across
6,500 slip combinations.

## 4. Load sensitivity

`Fz' = Fz · (1 − k·(Fz/Fz₀ − 1))`, k = 0.10. Twice the load gives 1.8× the
grip, not 2×. This is why weight transfer costs total grip, why anti-roll bars
shift balance between understeer and oversteer, and why heavy cars understeer.

## 5. Transient behaviour: relaxation length

Real tires need to roll a short distance before a slip change is fully felt
(≈ 0.45 m laterally, 0.15 m longitudinally). Instead of computing slip
directly (which divides by speed and explodes at 0 km/h), we track the
**contact patch deflection** u, the bent rubber:

```
du/dt = −V_slide − (|Vx| / σ) · u          slip = u / σ
```

- At speed, u settles to exactly the classic slip.
- At standstill, the relaxation term vanishes and u behaves like a spring: a
  parked car is held by its deflected rubber, with no jitter or creep.
- Integrated implicitly → stable at any speed.
- Below 5 m/s, a little carcass damping is faded in, and deflection is capped
  at the sliding limit (a bristle that slides stops winding up).

## 6. Wheel spin

Each wheel is a disc with spin inertia I (≈ 1.1 kg·m²):

```
I · dω/dt = T_drive − Fx·R − (T_brake + Crr·Fz·R)·sign(ω)
```

Brakes and rolling resistance are friction torques. They can stop the wheel
but never spin it backwards. If they can stop it within a step, ω = 0: the
wheel **locks**. Wheelspin and lockups are not scripted; they emerge.

## 7. Where forces act

- **Road normal force** acts along the *road's* normal at the contact point,
  with magnitude set by the spring. (Pushing along the tilted strut axis would
  invent ~5 % phantom braking whenever the body pitches. The acceleration
  test caught this.)
- **Tire forces** act at the contact patch in the road plane.

## 8. Validation (tests/test_main.cpp)

| Test | Checks against |
|---|---|
| curve peaks at 1, odd, slope = B·C | the formula's analytic properties |
| pure slip peak = μ·Fz; locked = 70–85 % | tire definition |
| friction ellipse never exceeded | combined-slip model |
| 2× load → 1.8× force | load sensitivity |
| parked car: < 0.1 mm creep in 5 s | low-speed model |
| coasting decel = Crr·m·g / (m + 4I/R²) | rolling resistance + wheel inertia |
| acceleration = (T/R − Crr·m·g) / (m + 4I/R²) | Newton's 2nd law |
| locked braking 0.70–0.86 g, then stays stopped | sliding friction |
| turn radius = L / tan δ at low speed | Ackermann geometry |
| sedan slides, top-heavy vehicle rolls | rollover threshold g·(t/2)/h |

## Known simplifications (next steps)

- Wheels have no vertical mass yet (no wheel hop); the tire has no vertical spring.
- No aligning torque (steering feel), camber thrust, or surface types yet.
- Tire forces act at ground level (roll centre at ground). Real suspension
  geometry raises the roll centre and reduces body roll.
- Powertrain is a placeholder (constant power, open diff, no gears).
