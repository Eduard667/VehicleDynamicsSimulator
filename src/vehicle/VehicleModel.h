#pragma once

#include <array>

#include "vehicle/Math.h"
#include "vehicle/Parameters.h"
#include "vehicle/Road.h"

namespace vehicle
{

    // Driver input after smoothing. throttle and brake are in [0, 1]; steer is in [−1, 1] with +1 = full left.
    struct DriverInput
    {
        double throttle = 0.0;
        double brake = 0.0;
        double steer = 0.0;
    };

    // The complete dynamic state: 24 values.
    //   Chassis (12): position (world), roll/pitch/yaw, body velocity (u, v, w), body angular rates (p, q, r).
    //   Wheels (12): the vertical height and vertical velocity of each wheel centre (8), and the spin of each
    //                wheel about its axle (4).
    struct VehicleState
    {
        Vec3 position;                                 // world [m]
        Vec3 euler;                                    // x = roll, y = pitch, z = yaw [rad]
        Vec3 bodyVelocity;                             // x = u (forward), y = v (left), z = w (up) [m/s]
        Vec3 bodyRates;                                // x = p (roll rate), y = q (pitch rate), z = r (yaw rate) [rad/s]
        std::array<double, 4> wheelHeight{};           // world z of each wheel centre [m]
        std::array<double, 4> wheelVerticalVelocity{}; // [m/s]
        std::array<double, 4> wheelSpin{};             // angular speed of each wheel [rad/s], positive = rolling forward
        std::array<double, 4> wheelAngle{};            // rotation of each wheel, integrated from its spin (for drawing) [rad]
        double time = 0.0;                             // [s]
    };

    // Corner order everywhere: 0 front left, 1 front right, 2 rear left, 3 rear right.
    struct CornerTelemetry
    {
        Vec3 attachment;                    // suspension attachment on the chassis, world [m]
        Vec3 contact;                       // tyre contact point on the road, world [m]
        double wheelHeight = 0.0;           // wheel centre, world z [m]
        double suspensionLength = 0.0;      // attachment to wheel centre [m]
        double suspensionCompression = 0.0; // free length − current length [m]; positive = compressed
        double suspensionForce = 0.0;       // upward force on the chassis from spring and damper [N]
        double roadHeight = 0.0;            // road surface under the tyre [m]
        double tyreCompression = 0.0;       // road height − wheel centre height [m]
        double tyreNormalForce = 0.0;       // vertical tyre force [N]
        bool inContact = false;
        double steerAngle = 0.0;        // wheel steer angle [rad]
        double slipAngle = 0.0;         // [rad]
        double slipRatio = 0.0;         // κ, dimensionless; positive when the wheel spins faster than the road speed
        double wheelSpeed = 0.0;        // wheel spin [rad/s]
        double rimSpeed = 0.0;          // wheel spin times radius [m/s]
        double lateralForce = 0.0;      // tyre force across the wheel [N]
        double longitudinalForce = 0.0; // tyre friction along the wheel [N]
        double rollingForce = 0.0;      // rolling resistance on the chassis [N]
    };

    struct VehicleTelemetry
    {
        std::array<CornerTelemetry, 4> corners{};
        int gear = 1;                   // 1 to 5 (1 when the powertrain is disabled)
        bool braking = false;           // brake pedal applied (for the brake lights)
        double engineRpm = 0.0;         // [rpm], zero when the powertrain is disabled
        double engineTorque = 0.0;      // [N·m] at the crankshaft
        double driveForce = 0.0;        // total drive force at the rear tyres [N]
        double forwardSpeed = 0.0;      // u [m/s]
        double lateralAccel = 0.0;      // body-frame lateral acceleration [m/s²], positive = left
        double longitudinalAccel = 0.0; // body-frame longitudinal acceleration [m/s²], positive = forward
        double verticalAccel = 0.0;     // body-frame vertical acceleration [m/s²]
        double roll = 0.0;              // [rad]
        double pitch = 0.0;             // [rad], positive = nose down
        double yaw = 0.0;               // [rad]
        double yawRate = 0.0;           // r [rad/s]
    };

    // Converts between body angular rates and Euler angle rates for the Z-Y-X convention used here.
    //   body rates from Euler rates:  p = φ̇ − ψ̇·sinθ,  q = θ̇·cosφ + ψ̇·sinφ·cosθ,  r = −θ̇·sinφ + ψ̇·cosφ·cosθ
    //   Euler rates from body rates:  φ̇ = p + (sinφ·q + cosφ·r)·tanθ,  θ̇ = cosφ·q − sinφ·r,  ψ̇ = (sinφ·q + cosφ·r)/cosθ
    Vec3 eulerRatesFromBodyRates(const Vec3 &euler, const Vec3 &bodyRates);
    Vec3 bodyRatesFromEulerRates(const Vec3 &euler, const Vec3 &eulerRates);

    // A six-degree-of-freedom car: a rigid chassis on four suspension corners. Each corner has a wheel with
    // vertical motion, spin, and a combined-slip tyre. The car drives over a Road.
    class VehicleModel
    {
    public:
        // Starts the car at rest in static equilibrium on the road, at world (x, y) facing `heading`.
        VehicleModel(const VehicleParams &params, const Road &road, double x, double y, double heading);

        void step(const DriverInput &input);             // advances one fixed timestep
        void reset();                                    // back to static equilibrium at the start position
        void placeAtSpeed(double forwardSpeed);          // sets the forward speed with the wheels rolling without slip
        void setParameters(const VehicleParams &params); // applies at once; the state is kept
        void setRoad(const Road &road);                  // a new road; the car keeps its place in the world

        const VehicleState &state() const noexcept { return state_; }
        int gear() const noexcept { return gearIndex_ + 1; }
        bool shifting() const noexcept { return shiftTimer_ > 0.0; }
        const VehicleTelemetry &telemetry() const noexcept { return telemetry_; }
        const VehicleParams &params() const noexcept { return params_; }
        const Road &road() const noexcept { return road_; }

    private:
        void refreshTelemetry(const DriverInput &input);

        VehicleParams params_;
        Road road_;
        double startX_;
        double startY_;
        double heading_;
        VehicleState state_;
        VehicleTelemetry telemetry_;
        int gearIndex_ = 0;       // 0 = first gear
        double shiftTimer_ = 0.0; // seconds left of the current gear change, during which the drive is cut
    };

} // namespace vehicle
