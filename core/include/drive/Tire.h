#pragma once

namespace drive {

// Pacejka "Magic Formula" curve, normalised so its peak is exactly 1.0 at s = 1.0:
//
//     y(s) = sin( C * atan( B*s - E*(B*s - atan(B*s)) ) )
//
//   C  shape: how far the force falls after the peak (sliding grip = sin(C*pi/2))
//   E  curvature: how rounded / sharp the peak is
//   B  stiffness: solved automatically so the peak lands on s = 1
struct MagicCurve {
    double B = 1.0;
    double C = 1.5;
    double E = 0.0;

    static MagicCurve withPeakAtOne(double C, double E);
    double eval(double s) const;
    double slopeAtZero() const { return B * C; }
};

// All numbers are physical and measurable on a tire test rig.
struct TireParams {
    // Peak friction coefficient at nominal load (dry asphalt, road tire ~1.0).
    double muLong = 1.05;
    double muLat = 1.00;

    // Where the force peaks.
    double peakSlipRatio = 0.12;  // 12 % wheel spin / lock
    double peakSlipAngle = 0.157; // rad (~9 degrees)

    // Curve shapes. Long C=1.5 -> locked-wheel grip ~79 % of peak; lat C=1.35 -> ~89 %.
    double shapeLongC = 1.50, shapeLongE = 0.50;
    double shapeLatC = 1.35, shapeLatE = 0.10;

    // Load sensitivity: twice the load gives less than twice the grip.
    // mu(Fz) = mu * (1 - loadSensitivity * (Fz/nominalLoad - 1))
    double nominalLoad = 3500.0;  // N
    double loadSensitivity = 0.10;

    // Transient behaviour: the contact patch has to deform before force builds.
    double relaxLengthLong = 0.15; // m rolled before ~63 % of a slip change is felt
    double relaxLengthLat = 0.45;  // m

    // Carcass damping, faded out above lowSpeedFade. Keeps a parked / slow car
    // from oscillating on its own tire springs (no effect on steady-state forces).
    double lowSpeedDampLong = 0.004; // s
    double lowSpeedDampLat = 0.040;  // s
    double lowSpeedFade = 5.0;       // m/s
    double lowSpeedSlipLimit = 3.0;  // max normalised deflection when nearly stopped

    double rollingResistance = 0.012; // Crr, typical passenger tire on asphalt

    // The tire as a spring: the sidewalls and air carry the load.
    double verticalStiffness = 200000.0; // N/m
    double verticalDamping = 150.0;      // N·s/m

    // A leaning tire pushes toward the side it leans to (camber thrust), as a
    // fraction of what the same angle of slip would give. Radial tires: ~0.1-0.2.
    double camberThrustRatio = 0.12;

    // Pneumatic trail: the cornering force acts this far behind the contact
    // centre at small slip, giving the self-aligning torque. It shrinks to
    // zero as the tire reaches its limit, which is why steering goes light.
    double pneumaticTrail = 0.035; // m
};

struct TireForce {
    double Fx = 0.0;    // N, + = forward  (along wheel heading)
    double Fy = 0.0;    // N, + = left     (sign follows slip angle)
    double usage = 0.0; // 0..1 fraction of the friction ellipse in use
    double trail = 0.0; // m behind the contact centre where Fy acts
};

// Steady-state tire: slip in, force out. Transient behaviour (relaxation) lives in Wheel.
class TireModel {
public:
    explicit TireModel(const TireParams& p = {});

    // slipRatio:     + = driving (tire turning faster than the road)
    // tanSlipAngle:  + = tire pointed left of its travel direction (force pushes left)
    // Fz:            normal load, N
    // leanLeft:      rad the wheel leans toward its left, relative to the road
    // grip:          surface friction multiplier (dry asphalt = 1)
    TireForce forces(double slipRatio, double tanSlipAngle, double Fz, double leanLeft = 0.0,
                     double grip = 1.0) const;

    // mu multiplier from load sensitivity.
    double loadFactor(double Fz) const;

    const TireParams& params() const { return m_p; }
    const MagicCurve& curveLong() const { return m_long; }
    const MagicCurve& curveLat() const { return m_lat; }

private:
    TireParams m_p;
    MagicCurve m_long;
    MagicCurve m_lat;
    double m_tanPeakAngle;
};

} // namespace drive
