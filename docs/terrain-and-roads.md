# Terrain, roads and surfaces

How the car finds the ground (`core/include/drive/Ground.h`, `Heightfield.h`)
and how the test world is generated (`world/src/RoadWorld.cpp`).

## 1. Surfaces

Every point of ground has a surface. It scales the tire's grip (both the
friction peak and the sliding grip, in every direction) and adds rolling
resistance:

| Surface | Grip vs dry asphalt | Extra rolling resistance (Crr) |
|---|---|---|
| dry asphalt | 1.00 | 0 |
| wet asphalt | 0.70 | 0.002 |
| gravel | 0.60 | 0.020 |
| grass | 0.45 | 0.050 |
| packed snow | 0.25 | 0.030 |
| ice | 0.08 | 0 |

These are approximate typical values for orientation, not measurements of a specific
tire. Not yet modelled: loose surfaces peaking at higher slip (gravel), standing water and
aquaplaning, and grip changing with temperature.

## 2. Heightfield ground

The terrain is a regular grid of heights (0.5 m apart, 32-bit floats), with
bilinear height between grid points and a surface per point. Each wheel's ray:

1. Marches along the ray in 5 cm steps until it passes below the surface.
2. Bisects 30 times for the exact crossing (sub-micrometre).
3. Takes the normal from central differences over one grid spacing, so it is smooth across
   cell edges and doesn't jolt the suspension.

**Weather** (`setWeather`) changes the surface *after* lookup. Rain turns asphalt into wet
asphalt; snow covers everything except ice. The stored world stays the same.

## 3. The generated road world

A 600 × 600 m world (1.44 million height points):

- **Hills:** four octaves of smooth value noise (wavelengths 220 m, 90 m, 35 m and 12 m;
  heights 14 m, 5 m, 1.2 m and 0.25 m). This layered-noise technique is the standard way to
  make terrain look natural.
- **Road:** two 3.5 m lanes winding along about 570 m (tightest bend about 50 m radius).
  Built the way a road engineer would:
  - its height profile follows the hills, smoothed over ±40 m;
  - its grade is **limited to 8 %** (forward and backward passes);
  - it is smoothed again to round off crests and dips;
  - it has a **2 % crown** (rain runs off), 1.5 m **gravel shoulders**, and a 10 m
    embankment blending into the hillside.
- **Features for the suspension:**
  - a speed hump, 3.7 m long and 7 cm high;
  - a pothole in the right lane, 6 cm deep and about 1.2 m across;
  - a 50 m rough patch with ±2 cm of broken surface.

## 4. The visualizer

`drive_viz` starts on the road (`--world flat` for the old test pad).

- **G** cycles the weather: dry, wet, snow.
- **O** toggles the autopilot (`world/src/RoadDriver.cpp`, shared with the tests): the
  robot driver follows the right-hand lane with pure pursuit and picks its speed from the
  curve ahead, v = √(0.45 · grip · g · R), so it slows for tight bends and slows more in the
  wet or snow. It eases the throttle for wheelspin and when the driven tires near their grip
  budget, and eases the brake when a wheel starts to lock.
- **Keyboard steering:** a key is all or nothing, so a full press steers to what the tires
  can use at the current speed: the geometry for 1 g of cornering, atan(L · g / v²), plus about
  2° for the front tires' slip angle, wound on at about 30°/s at the road wheels. Measured
  headless, this holds 0.87-0.89 g of steady cornering from 50 to 130 km/h with the front
  tires near their peak. Two earlier versions were wrong: a sharp limit made every tap a
  slide, and a too-generous one pushed the front tires far past their peak, so they scrubbed
  and the car lurched. An input aid, not physics.
- **You do have to slow for the tightest bends.** Cornering needs v²/R: the 49.5 m bends at
  75 km/h need 0.89 g, while this sedan's touring tires give about 0.8-0.85 g. A real car is
  the same; brake to about 65 km/h.
- The display shows the surface under each tire.

The terrain is drawn in 128 × 128 m chunks, because raylib's 16-bit indices address at most
65,535 vertices per mesh.

Known cosmetic limits of this debug view: surface colours are interpolated between 1 m grid
points (zig-zag shoulder edges), and there are no lane markings yet. Neither affects the
physics, which uses the exact surface at each tire.

## 5. Validation

| Test | Checks against |
|---|---|
| raycast on a plane | exact height and normal (to float precision) |
| rolling down a 10 % hill in neutral | a = g (sin θ − Crr cos θ) · m / (m + 4 I/R²), 2 % |
| brakes on a 10 % hill | the car stays put (< 1 mm in 3 s) |
| locked-wheel braking, wet vs dry | ratio = wet grip 0.70 (measured 0.59 g vs 0.84 g; snow 0.21 g) |
| coasting on gravel | a = (Crr_tire + Crr_gravel) · m g / m_eff, 3 % |
| 7 cm speed hump at 40 km/h | body peak vertical accel < 30 % of the wheel's (1.7 g wheel, 0.4 g body); body rises less than the hump |
| generated road | steepest grade ≤ 8 % (measured 8.0 %); a car settles on asphalt with all wheels down |
| robot driver on the road | completes it dry, wet and snow with body sideslip < 4° (measured 1.0°, 1.4°, 2.4°) |
| automatic downshifts | hard non-ABS braking from 100 km/h never over-revs |
| manual mode | 5th → 1st at 150 km/h is still allowed |
