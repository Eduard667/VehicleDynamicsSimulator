#pragma once

namespace vehicle
{

    // Inputs for one tyre's horizontal force. Forces are in the wheel frame: x along the rolling direction,
    // y across it.
    struct TyreInput
    {
        double normalForce = 0.0;         // vertical tyre force [N]; zero in the air
        double longitudinalSpeed = 0.0;   // contact patch velocity along the wheel [m/s]
        double lateralSpeed = 0.0;        // contact patch velocity across the wheel [m/s]
        double slipRatio = 0.0;           // κ, dimensionless
        double cornerStiffness = 70000.0; // Cα [N/rad]
        double slipStiffness = 20000.0;   // Cκ [N per unit slip ratio]
        double gripCoefficient = 1.0;     // μ
    };

    struct TyreOutput
    {
        double slipAngle = 0.0;         // α [rad]
        double longitudinalForce = 0.0; // [N], along the wheel
        double lateralForce = 0.0;      // [N], across the wheel, opposes the sliding
    };

    // Combined-slip tyre force with a single friction limit.
    //
    //   α  = atan2(v_lat, |v_long| + 0.5)              slip angle; the floor keeps it smooth at standstill
    //   κ  = given by the caller                        slip ratio
    //   d_x = Cκ·κ,   d_y = Cα·α                       linear demands in each direction
    //   s  = sqrt(d_x² + d_y²)                         combined slip
    //   |F| = μ·Fz·tanh(s / (μ·Fz))                    saturates at the friction limit
    //   F_long = |F|·d_x/s,   F_lat = −|F|·d_y/s        the force keeps the direction of the combined slip
    //
    // This gives the linear slopes Cκ and Cα for small slip, and a friction circle for large slip.
    TyreOutput computeTyreForces(const TyreInput &input);

} // namespace vehicle
