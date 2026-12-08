#pragma once

#include <array>

namespace vehicle
{

    // One point of an engine torque curve.
    struct EngineCurvePoint
    {
        double rpm = 0.0;
        double torque = 0.0; // [N·m]
    };

    // Engine and five-speed gearbox. When `enabled` is false, the car uses the flat `maxDriveForce` instead.
    struct Powertrain
    {
        bool enabled = false;
        std::array<double, 5> gearRatios{3.760, 2.269, 1.556, 1.156, 0.936}; // 1st to 5th
        double finalDrive = 4.300;
        double driveEfficiency = 0.80; // transmission and differential losses
        double idleRpm = 800.0;
        double upshiftRpm = 6500.0;      // shift up at this engine speed
        double downshiftRpm = 2500.0;    // shift down below this engine speed
        double redlineRpm = 7000.0;      // no torque above this speed
        double shiftInterruption = 0.55; // [s] drive torque is cut while the clutch is disengaged for a gear change
        std::array<EngineCurvePoint, 5> torqueCurve{{
            {900.0, 95.0},
            {2500.0, 120.0},
            {5000.0, 130.0},
            {6500.0, 125.0},
            {7000.0, 118.0},
        }};
    };

    // Settings shared by the two wheels of one axle.
    struct AxleParams
    {
        double springStiffness = 27000.0;  // ks [N/m]
        double damperCoefficient = 2800.0; // cs [N·s/m]
        double freeLength = 0.40;          // L0 [m], attachment-to-wheel-centre length with no load
        double unsprungMass = 22.0;        // mu [kg], per wheel
        double tyreStiffness = 170000.0;   // kt [N/m], vertical tyre stiffness
        double tyreDamping = 0.0;          // ct [N·s/m], optional vertical tyre damping
        double cornerStiffness = 70000.0;  // lateral tyre stiffness Cα [N/rad] per wheel
        double slipStiffness = 20000.0;    // longitudinal tyre stiffness Cκ [N per unit slip ratio]
        double wheelRadius = 0.268;        // effective rolling radius R [m]
        double wheelInertia = 0.5;         // rotational inertia of wheel and tyre Iw [kg·m²]
    };

    // Whole-car settings. Units are SI throughout.
    struct VehicleParams
    {
        double mass = 1100.0;             // sprung (chassis) mass [kg]
        double inertiaRoll = 450.0;       // Ixx [kg·m²]
        double inertiaPitch = 1800.0;     // Iyy [kg·m²]
        double inertiaYaw = 2100.0;       // Izz [kg·m²]
        double distanceToFrontAxle = 1.3; // lf [m], centre of gravity to front axle
        double distanceToRearAxle = 1.4;  // lr [m], centre of gravity to rear axle
        double halfTrack = 0.78;          // half the distance between left and right wheels [m]
        double attachmentHeight = -0.1;   // suspension attachment height relative to the centre of gravity [m]
        double gripCoefficient = 1.0;     // μ, friction coefficient between tyre and road
        double maxDriveForce = 6000.0;    // total drive force at the rear wheels at standstill [N], when no powertrain is used
        double topSpeed = 45.0;           // [m/s] flat-force drive fades to zero at this speed
        double maxBrakeForce = 13000.0;   // total brake force [N]
        double frontBrakeShare = 0.6;     // fraction of brake force sent to the front axle
        double rollingResistance = 0.012; // rolling resistance coefficient
        double dragArea = 1.5;            // CdA [m²]
        double airDensity = 1.2;          // [kg/m³]
        double maxSteerAngle = 0.5;       // [rad] front wheel angle at full steering input
        double gravity = 9.81;            // [m/s²]
        double timeStep = 0.001;          // fixed physics step [s]
        AxleParams front{};
        AxleParams rear{34000.0, 2600.0, 0.40, 40.0, 220000.0, 0.0, 70000.0, 20000.0, 0.31, 1.5};
        Powertrain powertrain{};
    };

    // Engine torque at an engine speed, from the torque curve. Zero above the redline.
    double engineTorque(const Powertrain &powertrain, double rpm);

    // Parameters for a 1993 Mazda MX-5 (NA) 1.6 litre, from published specifications where available. Values
    // marked "estimate" are not published and are set from typical values for a car of this class. See the README.
    VehicleParams mazdaMx5Na1993();

    // Throws std::invalid_argument naming the first invalid value.
    void validate(const VehicleParams &params);

} // namespace vehicle
