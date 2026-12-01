# Suspension

How the body, wheels and road are connected (`core/src/Suspension.cpp`,
`core/src/Wheel.cpp`, `Vehicle::applyAntiRollBars`).

## 1. Two springs in series: the quarter car

```
   body (its share of the car)
     │  spring + damper + bump stop + anti-roll bar + linkage
   wheel, hub, brake  (unsprung mass, 42 kg: 22 suspension + 20 wheel and tire)
     │  tire: 200 kN/m spring, small damper; pushes only, never pulls
   road
```

Two natural frequencies follow, and both are tested against the textbook
quarter-car equation:

```latex
m_s m_u \omega^4 - \left(m_s (k + k_t) + m_u k\right)\omega^2 + k k_t = 0
```

| Mode | Reference sedan | What you feel |
|---|---|---|
| body bounce | ~1.6 Hz | the slow "float" over long bumps |
| wheel hop | ~11.8 Hz | the wheel skipping on sharp bumps; brief loss of grip |

### Keeping it exact

The body's rigid mass is the *whole* car, so the wheels' straight-line
inertia is always included. Each wheel adds one freedom, sliding along its
strut. Along the strut direction d (toward the road):

```latex
m_u\,(a_{mount}\cdot d + \ddot{x}) = F_{spring} + F_{arb} + F_{link} + F_z\,(n\cdot d) + m_u\,(g\cdot d)
```

The body receives the road's normal force at the contact point plus the
reaction −m_u·ẍ·d at the wheel. Total momentum is conserved, and at rest the
road loads sum exactly to the car's weight. The spring carries the body; the
tire carries body and wheel.

A droop stop holds the wheel at full extension when the car is airborne.

## 2. Anti-roll bars

A torsion bar per axle, acting at each wheel with
F = k_arb · (compression_left − compression_right). It resists roll without
stiffening straight bumps (both sides compress together, so the bar does nothing).

A stiffer **front** bar moves more of the cornering weight transfer onto the
front tires. Because of tire load sensitivity, they then lose grip first:
**understeer**. A stiffer rear bar does the opposite. Measured on the reference
sedan at 0.6 g, tripling the front bar moves the front's share of weight
transfer from 54 % to 63 % and cuts roll from 2.3° to 1.7°.

## 3. Roll centres

The suspension linkage carries part of each tire's sideways force into the body
directly, along a line from the contact patch to the **roll centre** (on the car's
centreline, at `roll_center_height_m`). That part of the weight transfer bypasses
the springs, as a vertical "jacking" force:

```latex
F_{link} = -F_{side}\,\frac{h_{rc}}{z_{wheel}}
```

Higher roll centres mean less body roll and more jacking.

**What we avoid:** many simulations move the tire force up to the roll-centre
height instead. That wrongly *reduces the total* weight transfer by about h_rc/h_cg
(about 15 % here). Here the forces stay at the road, so the total stays at the
textbook m·a·h/t, and a test checks that the roll moments balance at the full
centre-of-mass height.

## 4. Camber

- `static_camber_deg` at ride height (negative = top of the wheel leans in).
- `camber_gain_deg_per_m` as the suspension compresses from ride height.
- **Plus body roll:** the outside wheel leans out with the body and loses negative
  camber; the inside one gains it.

A leaning tire pushes toward its lean (**camber thrust**). It is modelled as
extra slip angle (`camber_thrust_ratio` × lean), so it shares the tire's
friction-ellipse grip budget and saturates with it.

## 5. Self-aligning torque

The cornering force acts a **pneumatic trail** (`pneumatic_trail_m`, about 35 mm)
behind the contact centre, twisting the wheel back toward its direction of
travel. The trail fades to zero as the tire reaches its limit, so the aligning
torque peaks before the cornering force does. That is the classic "steering
goes light just before the front washes out" warning. It is applied to the body
as a yaw torque and shown in the visualizer. It is the basis for steering-wheel
force feedback later.

## 6. Part fields

`suspensions/*.json` (per axle): `unsprung_mass_kg`, `anti_roll_bar_n_per_m`,
`roll_center_height_m`, `static_camber_deg`, `camber_gain_deg_per_m`, plus the
spring, damper and bump-stop fields.
`wheels/*.json`: `mass_kg`.
`tires/*.json`: `vertical_stiffness_n_per_m`, `vertical_damping_n_s_per_m`,
`camber_thrust_ratio`, `pneumatic_trail_m`.

## 7. Validation

| Test | Checks against |
|---|---|
| static sag and tire squash | Hooke's law: spring carries body only, tire carries body + wheel, minus jacking |
| body bounce | quarter-car lower frequency (~1.6 Hz), 2 % |
| wheel hop | √((k + k_t)/m_u) / 2π (~11.8 Hz) with the body pinned, as on a real rig |
| roll moment balance in a 0.6 g turn | full CoM height, within 2 % |
| stiffer front bar | front share of weight transfer up, roll down |
| higher roll centres | ≥ 20 % less roll |
| camber in a corner | outside wheel loses negative camber, inside gains it |
| camber thrust | ratio × cornering stiffness × lean, 2 % |
| steering goes light | aligning torque zero at peak grip while the cornering force is at its maximum |

## Known simplifications (next steps)

- No anti-dive or anti-squat geometry; longitudinal forces act at the road.
- Roll centres are fixed (real ones move as the suspension travels).
- Camber gain is linear; toe change with travel (bump steer) is not modelled.
- No steering system yet (rack, caster, kingpin, mechanical trail); the aligning
  torque is the tire's part only.
- Effective rolling radius ignores tire squash (about 17 mm at rest).
