#include "vehicle/VehicleModel.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "vehicle/Rk4.h"
#include "vehicle/Tyre.h"

namespace vehicle
{
    namespace
    {

        // Packing the 24 state values into one array, so the integrator can treat the car as a plain ODE

        constexpr double kPi = 3.14159265358979323846;
        constexpr std::size_t kStateSize = 24;
        using StateArray = std::array<double, kStateSize>;

        constexpr std::size_t kPositionIndex = 0;       // x, y, z
        constexpr std::size_t kEulerIndex = 3;          // roll, pitch, yaw
        constexpr std::size_t kVelocityIndex = 6;       // u, v, w
        constexpr std::size_t kRateIndex = 9;           // p, q, r
        constexpr std::size_t kWheelHeightIndex = 12;   // four wheel heights
        constexpr std::size_t kWheelVelocityIndex = 16; // four wheel vertical velocities
        constexpr std::size_t kWheelSpinIndex = 20;     // four wheel spins

        // Speed floor for the slip ratio [m/s]. Without it, κ = (ωR − v)/v blows up when the car is stopped.
        constexpr double kSlipSpeedFloor = 1.0;

        void storeVec3(StateArray &y, std::size_t index, const Vec3 &v)
        {
            y[index] = v.x;
            y[index + 1] = v.y;
            y[index + 2] = v.z;
        }

        Vec3 loadVec3(const StateArray &y, std::size_t index)
        {
            return Vec3{y[index], y[index + 1], y[index + 2]};
        }

        StateArray pack(const VehicleState &s)
        {
            StateArray y{};
            storeVec3(y, kPositionIndex, s.position);
            storeVec3(y, kEulerIndex, s.euler);
            storeVec3(y, kVelocityIndex, s.bodyVelocity);
            storeVec3(y, kRateIndex, s.bodyRates);
            for (std::size_t c = 0; c < 4; ++c)
            {
                y[kWheelHeightIndex + c] = s.wheelHeight[c];
                y[kWheelVelocityIndex + c] = s.wheelVerticalVelocity[c];
                y[kWheelSpinIndex + c] = s.wheelSpin[c];
            }
            return y;
        }

        VehicleState unpack(const StateArray &y, double time)
        {
            VehicleState s;
            s.position = loadVec3(y, kPositionIndex);
            s.euler = loadVec3(y, kEulerIndex);
            s.bodyVelocity = loadVec3(y, kVelocityIndex);
            s.bodyRates = loadVec3(y, kRateIndex);
            for (std::size_t c = 0; c < 4; ++c)
            {
                s.wheelHeight[c] = y[kWheelHeightIndex + c];
                s.wheelVerticalVelocity[c] = y[kWheelVelocityIndex + c];
                s.wheelSpin[c] = y[kWheelSpinIndex + c];
            }
            s.time = time;
            return s;
        }

        // Geometry and per-corner settings.

        bool isFrontCorner(int corner)
        {
            return corner < 2;
        }

        bool isLeftCorner(int corner)
        {
            return corner % 2 == 0;
        }

        bool isDrivenCorner(int corner)
        {
            return !isFrontCorner(corner); // rear-wheel drive
        }

        const AxleParams &axleFor(int corner, const VehicleParams &params)
        {
            if (isFrontCorner(corner))
            {
                return params.front;
            }
            return params.rear;
        }

        // Where the suspension attaches to the chassis, in body coordinates.
        Vec3 attachmentInBody(int corner, const VehicleParams &params)
        {
            Vec3 r;
            if (isFrontCorner(corner))
            {
                r.x = params.distanceToFrontAxle;
            }
            else
            {
                r.x = -params.distanceToRearAxle;
            }
            if (isLeftCorner(corner))
            {
                r.y = params.halfTrack;
            }
            else
            {
                r.y = -params.halfTrack;
            }
            r.z = params.attachmentHeight;
            return r;
        }

        double ackermannSteering(int corner, const VehicleParams &params, const DriverInput &input)
        {
            if(!isFrontCorner(corner))
                return 0.0;

            const double centreAngle = input.steer * params.maxSteerAngle; // imaginary wheel at centre of front axle, used os a reference for calculating the turn
            const double wheelbase = params.distanceToFrontAxle + params.distanceToRearAxle;
            const double turn = tan(centreAngle);

            const double frontLeftAngle = atan((wheelbase * turn) / (wheelbase - params.halfTrack * turn));
            const double frontRightAngle = atan((wheelbase * turn) / (wheelbase + params.halfTrack * turn));

            if (corner == 0)
            {
                return frontLeftAngle;
            }
            return frontRightAngle;
        }

        // Front wheels steer. The steer input is in [−1, 1] and the angle is proportional to it.
        double steerAngleFor(int corner, const VehicleParams &params, const DriverInput &input)
        {
            return ackermannSteering(corner, params, input);
        }

        // Smooth sign: close to ±1 when the speed is well above 0.2 m/s, and zero at rest.
        double smoothSign(double speed)
        {
            return speed / (std::fabs(speed) + 0.2);
        }

        // Drive at the tyres, for the whole car. With the powertrain enabled, the engine torque is taken from the
        // curve at the engine speed implied by the road speed, multiplied by the gear and the final drive, and reduced
        // by the driveline efficiency. Otherwise the flat drive force is used, fading out at top speed.
        struct DriveState
        {
            double totalForce = 0.0; // [N] at the tyres, shared by the driven wheels
            double rpm = 0.0;        // [rpm]
            double torque = 0.0;     // [N·m] at the crankshaft
        };

        double engineRpmInGear(double roadSpeed, const VehicleParams &params, int gearIndex)
        {
            const Powertrain &pt = params.powertrain;
            const double overall = pt.gearRatios[gearIndex] * pt.finalDrive;
            return std::fabs(roadSpeed) / params.rear.wheelRadius * overall * 60.0 / (2.0 * kPi);
        }

        DriveState computeDrive(const VehicleState &s, const VehicleParams &params, const DriverInput &input, int gearIndex,
                                bool shifting)
        {
            DriveState drive;
            if (!params.powertrain.enabled)
            {
                const double fade = std::max(0.0, 1.0 - std::fabs(s.bodyVelocity.x) / params.topSpeed);
                drive.totalForce = params.maxDriveForce * input.throttle * fade;
                return drive;
            }
            const Powertrain &pt = params.powertrain;
            drive.rpm = std::max(engineRpmInGear(s.bodyVelocity.x, params, gearIndex), pt.idleRpm);
            drive.torque = engineTorque(pt, drive.rpm) * input.throttle;
            if (shifting)
            {
                drive.torque = 0.0; // the clutch is disengaged, so no torque reaches the wheels
            }
            const double overall = pt.gearRatios[gearIndex] * pt.finalDrive;
            drive.totalForce = drive.torque * overall * pt.driveEfficiency / params.rear.wheelRadius;
            return drive;
        }

        // The share of the total drive force that goes to one corner: the rear wheels share it equally.
        double driveShareFor(int corner, double totalForce)
        {
            if (isDrivenCorner(corner))
            {
                return 0.5 * totalForce;
            }
            return 0.0;
        }

        // Brake force magnitude at one corner (positive). Applied as a torque that opposes the wheel's spin.
        double brakeForceFor(int corner, const VehicleParams &params, const DriverInput &input)
        {
            const double total = params.maxBrakeForce * input.brake;
            if (isFrontCorner(corner))
            {
                return 0.5 * params.frontBrakeShare * total;
            }
            return 0.5 * (1.0 - params.frontBrakeShare) * total;
        }

        // Aerodynamic drag, always opposing the forward motion. Applied at the centre of gravity.
        Vec3 dragForceInBody(const VehicleParams &params, const Vec3 &velocity)
        {
            const double drag = -0.5 * params.airDensity * params.dragArea * std::fabs(velocity.x) * velocity.x;
            return Vec3{drag, 0.0, 0.0};
        }

        
        // Evaluation of the equations of motion at one state.
         

        struct CornerDetail
        {
            CornerTelemetry telemetry;
            Vec3 attachmentInBody;
            Vec3 contactInBody;
            Vec3 suspensionForceInBody; // upward spring and damper force, expressed in the body frame
            Vec3 tyreForceInBody;       // horizontal tyre and rolling force, expressed in the body frame
            double wheelAcceleration = 0.0;
            double spinAcceleration = 0.0;
        };

        struct Evaluation
        {
            std::array<CornerDetail, 4> corners{};
            Vec3 bodyAcceleration;        // u̇, v̇, ẇ
            Vec3 bodyAngularAcceleration; // ṗ, q̇, ṙ
            Vec3 eulerRates;              // φ̇, θ̇, ψ̇
            Vec3 worldVelocity;           // ẋ, ẏ, ż
            StateArray derivative{};
        };

        // Everything at one corner: suspension force, vertical tyre force, the wheel's spin, and the horizontal
        // tyre force from the combined-slip model. The results go into `detail`, with forces in body coordinates.
        void evaluateCorner(const VehicleState &s, const Mat3 &r, const Vec3 &worldVelocity, int corner,
                            const VehicleParams &params, const Road &road, const DriverInput &input, double totalDriveForce,
                            CornerDetail &detail)
        {
            const AxleParams &axle = axleFor(corner, params);
            CornerTelemetry &t = detail.telemetry;

            // Attachment point: world position and velocity.
            detail.attachmentInBody = attachmentInBody(corner, params);
            t.attachment = s.position + rotate(r, detail.attachmentInBody);
            const Vec3 attachmentVelocity = worldVelocity + rotate(r, cross(s.bodyRates, detail.attachmentInBody));

            // Road under the tyre. The contact patch is directly below the attachment.
            const RoadSample surface = road.sample(t.attachment.x, t.attachment.y);
            t.roadHeight = surface.height;
            t.contact = Vec3{t.attachment.x, t.attachment.y, surface.height};

            // Suspension: a spring with free length L0, and a damper on the rate of change of length.
            const double wheelZ = s.wheelHeight[corner];
            const double wheelVz = s.wheelVerticalVelocity[corner];
            t.wheelHeight = wheelZ;
            t.suspensionLength = t.attachment.z - wheelZ;
            t.suspensionCompression = axle.freeLength - t.suspensionLength;
            const double springForce = axle.springStiffness * t.suspensionCompression;
            const double damperForce = -axle.damperCoefficient * (attachmentVelocity.z - wheelVz);
            t.suspensionForce = springForce + damperForce;

            // Vertical tyre force. The tyre cannot pull, so the force is never negative.
            t.tyreCompression = surface.height - wheelZ;
            const double roadVerticalSpeed = surface.slopeX * attachmentVelocity.x + surface.slopeY * attachmentVelocity.y;
            t.tyreNormalForce = std::max(0.0, axle.tyreStiffness * t.tyreCompression + axle.tyreDamping * (roadVerticalSpeed - wheelVz));
            t.inContact = t.tyreNormalForce > 0.0;

            detail.suspensionForceInBody = t.suspensionForce * r.row2;
            detail.wheelAcceleration = (t.tyreNormalForce - axle.unsprungMass * params.gravity - t.suspensionForce) / axle.unsprungMass;

            // Contact patch velocity, including the chassis rotation.
            detail.contactInBody = rotateTransposed(r, t.contact - s.position);
            const Vec3 contactVelocity = s.bodyVelocity + cross(s.bodyRates, detail.contactInBody);

            t.steerAngle = steerAngleFor(corner, params, input);
            const double cosSteer = std::cos(t.steerAngle);
            const double sinSteer = std::sin(t.steerAngle);
            const double longitudinalSpeed = cosSteer * contactVelocity.x + sinSteer * contactVelocity.y;
            const double lateralSpeed = -sinSteer * contactVelocity.x + cosSteer * contactVelocity.y;

            // Slip ratio κ = (rim speed − road speed) / road speed. Positive when the wheel spins faster than it rolls.
            const double radius = axle.wheelRadius;
            const double rimSpeed = s.wheelSpin[corner] * radius;
            const double slipRatio = (rimSpeed - longitudinalSpeed) / std::max(std::fabs(longitudinalSpeed), kSlipSpeedFloor);

            // Tyre friction in the wheel frame. A contact at zero load gives zero force.
            TyreInput tyreInput;
            tyreInput.normalForce = t.tyreNormalForce;
            tyreInput.longitudinalSpeed = longitudinalSpeed;
            tyreInput.lateralSpeed = lateralSpeed;
            tyreInput.slipRatio = slipRatio;
            tyreInput.cornerStiffness = axle.cornerStiffness;
            tyreInput.slipStiffness = axle.slipStiffness;
            tyreInput.gripCoefficient = params.gripCoefficient;
            const TyreOutput tyre = computeTyreForces(tyreInput);

            // Rolling resistance acts on the chassis, opposing the road speed. It is a loss, not a wheel torque.
            const double rolling = -params.rollingResistance * t.tyreNormalForce * smoothSign(longitudinalSpeed);

            // Wheel spin: the drive torque goes in, the brake torque opposes the rim motion, and the tyre friction
            // reacts on the wheel through the radius.
            const double driveTorque = driveShareFor(corner, totalDriveForce) * radius;
            const double brakeTorque = brakeForceFor(corner, params, input) * radius * smoothSign(rimSpeed);
            detail.spinAcceleration = (driveTorque - brakeTorque - tyre.longitudinalForce * radius) / axle.wheelInertia;

            t.slipAngle = tyre.slipAngle;
            t.slipRatio = slipRatio;
            t.wheelSpeed = s.wheelSpin[corner];
            t.rimSpeed = rimSpeed;
            t.longitudinalForce = tyre.longitudinalForce;
            t.lateralForce = tyre.lateralForce;
            t.rollingForce = rolling;

            // Rotate the wheel-frame forces into the body frame. Only the horizontal components are kept.
            const double chassisLongitudinal = tyre.longitudinalForce + rolling;
            detail.tyreForceInBody = Vec3{
                cosSteer * chassisLongitudinal - sinSteer * tyre.lateralForce,
                sinSteer * chassisLongitudinal + cosSteer * tyre.lateralForce,
                0.0,
            };
        }

        Evaluation evaluate(const VehicleState &s, const VehicleParams &params, const Road &road, const DriverInput &input,
                            int gearIndex, bool shifting)
        {
            Evaluation e;
            const DriveState drive = computeDrive(s, params, input, gearIndex, shifting);
            const Mat3 r = rotationFromEuler(s.euler.x, s.euler.y, s.euler.z);
            e.worldVelocity = rotate(r, s.bodyVelocity);

            // Gravity acts at the centre of gravity, so it produces a force but no moment.
            Vec3 force = rotateTransposed(r, Vec3{0.0, 0.0, -params.mass * params.gravity});
            force = force + dragForceInBody(params, s.bodyVelocity);
            Vec3 moment{};

            for (int corner = 0; corner < 4; ++corner)
            {
                CornerDetail &detail = e.corners[corner];
                evaluateCorner(s, r, e.worldVelocity, corner, params, road, input, drive.totalForce, detail);
                force = force + detail.suspensionForceInBody + detail.tyreForceInBody;
                moment = moment + cross(detail.attachmentInBody, detail.suspensionForceInBody) + cross(detail.contactInBody, detail.tyreForceInBody);
            }

            // Newton-Euler equations in the body frame. The inertia is diagonal, because the chassis is symmetric.
            //   F = m·(V̇ + ω × V)      and      I·ω̇ = M − ω × (I·ω)
            const double u = s.bodyVelocity.x;
            const double v = s.bodyVelocity.y;
            const double w = s.bodyVelocity.z;
            const double p = s.bodyRates.x;
            const double q = s.bodyRates.y;
            const double rate = s.bodyRates.z;
            const double m = params.mass;
            const double ixx = params.inertiaRoll;
            const double iyy = params.inertiaPitch;
            const double izz = params.inertiaYaw;

            e.bodyAcceleration = Vec3{
                force.x / m + rate * v - q * w,
                force.y / m + p * w - rate * u,
                force.z / m + q * u - p * v,
            };
            e.bodyAngularAcceleration = Vec3{
                (moment.x - (izz - iyy) * q * rate) / ixx,
                (moment.y - (ixx - izz) * rate * p) / iyy,
                (moment.z - (iyy - ixx) * p * q) / izz,
            };
            e.eulerRates = eulerRatesFromBodyRates(s.euler, s.bodyRates);

            // Pack the derivative in the same layout as the state.
            storeVec3(e.derivative, kPositionIndex, e.worldVelocity);
            storeVec3(e.derivative, kEulerIndex, e.eulerRates);
            storeVec3(e.derivative, kVelocityIndex, e.bodyAcceleration);
            storeVec3(e.derivative, kRateIndex, e.bodyAngularAcceleration);
            for (std::size_t c = 0; c < 4; ++c)
            {
                e.derivative[kWheelHeightIndex + c] = s.wheelVerticalVelocity[c];
                e.derivative[kWheelVelocityIndex + c] = e.corners[c].wheelAcceleration;
                e.derivative[kWheelSpinIndex + c] = e.corners[c].spinAcceleration;
            }
            return e;
        }

        
        // Static equilibrium at rest: the starting pose, with no initial motion

        struct StaticResidual
        {
            std::array<double, 3> value{}; // total vertical force [N], roll moment [N·m], pitch moment [N·m]
            std::array<double, 4> wheelHeight{};
        };

        // Unknowns: chassis height, roll and pitch. For a given pose, each wheel is in vertical equilibrium, so
        //   kt·(zr − zu) = mu·g + ks·(L0 − (zA − zu))   ⇒   zu = (kt·zr − mu·g − ks·L0 + ks·zA) / (kt + ks)
        // and the spring force on the chassis is ks·(L0 − (zA − zu)). The residuals are the total spring force minus
        // M·g, and the roll and pitch moments of the spring forces about the centre of gravity.
        StaticResidual staticResidual(const std::array<double, 3> &unknown, double x, double y, double yaw,
                                      const VehicleParams &params, const Road &road)
        {
            const Vec3 position{x, y, unknown[0]};
            const Mat3 r = rotationFromEuler(unknown[1], unknown[2], yaw);

            StaticResidual out;
            double springTotal = 0.0;
            Vec3 moment{};
            for (int corner = 0; corner < 4; ++corner)
            {
                const AxleParams &axle = axleFor(corner, params);
                const Vec3 attachmentBody = attachmentInBody(corner, params);
                const Vec3 attachment = position + rotate(r, attachmentBody);
                const double roadHeight = road.sample(attachment.x, attachment.y).height;

                const double ks = axle.springStiffness;
                const double kt = axle.tyreStiffness;
                const double muG = axle.unsprungMass * params.gravity;
                const double wheelZ = (kt * roadHeight - muG - ks * axle.freeLength + ks * attachment.z) / (kt + ks);
                const double spring = ks * (axle.freeLength - (attachment.z - wheelZ));

                out.wheelHeight[corner] = wheelZ;
                springTotal += spring;
                moment = moment + cross(attachmentBody, spring * r.row2);
            }
            out.value = {springTotal - params.mass * params.gravity, moment.x, moment.y};
            return out;
        }

        struct StaticPose
        {
            Vec3 position;
            Vec3 euler;
            std::array<double, 4> wheelHeight{};
        };

        double worstResidual(const std::array<double, 3> &value)
        {
            return std::max({std::fabs(value[0]), std::fabs(value[1]), std::fabs(value[2])});
        }

        // Newton's method on (height, roll, pitch), with a finite-difference Jacobian.
        StaticPose solveStaticPose(const VehicleParams &params, const Road &road, double x, double y, double yaw)
        {
            constexpr int kMaxIterations = 60;
            constexpr double kTolerance = 1e-6; // N and N·m
            constexpr double kStep = 1e-7;

            std::array<double, 3> unknown{0.3, 0.0, 0.0};
            StaticResidual residual = staticResidual(unknown, x, y, yaw, params, road);

            for (int iteration = 0; iteration < kMaxIterations && worstResidual(residual.value) >= kTolerance; ++iteration)
            {
                Matrix3 jacobian{};
                for (int column = 0; column < 3; ++column)
                {
                    std::array<double, 3> bumped = unknown;
                    bumped[column] += kStep;
                    const StaticResidual perturbed = staticResidual(bumped, x, y, yaw, params, road);
                    for (int row = 0; row < 3; ++row)
                    {
                        jacobian[row][column] = (perturbed.value[row] - residual.value[row]) / kStep;
                    }
                }
                const std::array<double, 3> step = solve3x3(jacobian, {-residual.value[0], -residual.value[1], -residual.value[2]});
                for (int i = 0; i < 3; ++i)
                {
                    unknown[i] += step[i];
                }
                residual = staticResidual(unknown, x, y, yaw, params, road);
            }

            if (worstResidual(residual.value) >= kTolerance)
            {
                throw std::runtime_error("static equilibrium did not converge");
            }

            StaticPose pose;
            pose.position = Vec3{x, y, unknown[0]};
            pose.euler = Vec3{unknown[1], unknown[2], yaw};
            pose.wheelHeight = residual.wheelHeight;
            return pose;
        }

    } // namespace

    // Public functions

    Vec3 eulerRatesFromBodyRates(const Vec3 &euler, const Vec3 &bodyRates)
    {
        const double sinRoll = std::sin(euler.x);
        const double cosRoll = std::cos(euler.x);
        const double tanPitch = std::tan(euler.y);
        const double cosPitch = std::cos(euler.y);
        const double p = bodyRates.x;
        const double q = bodyRates.y;
        const double r = bodyRates.z;
        const double headingTerm = (sinRoll * q + cosRoll * r);
        return Vec3{
            p + headingTerm * tanPitch,
            cosRoll * q - sinRoll * r,
            headingTerm / cosPitch,
        };
    }

    Vec3 bodyRatesFromEulerRates(const Vec3 &euler, const Vec3 &eulerRates)
    {
        const double sinRoll = std::sin(euler.x);
        const double cosRoll = std::cos(euler.x);
        const double sinPitch = std::sin(euler.y);
        const double cosPitch = std::cos(euler.y);
        const double rollRate = eulerRates.x;
        const double pitchRate = eulerRates.y;
        const double yawRate = eulerRates.z;
        return Vec3{
            rollRate - yawRate * sinPitch,
            pitchRate * cosRoll + yawRate * sinRoll * cosPitch,
            -pitchRate * sinRoll + yawRate * cosRoll * cosPitch,
        };
    }

    VehicleModel::VehicleModel(const VehicleParams &params, const Road &road, double x, double y, double heading)
        : params_(params), road_(road), startX_(x), startY_(y), heading_(heading)
    {
        validate(params_);
        reset();
    }

    void VehicleModel::reset()
    {
        const StaticPose pose = solveStaticPose(params_, road_, startX_, startY_, heading_);
        state_ = VehicleState{};
        gearIndex_ = 0;
        shiftTimer_ = 0.0;
        state_.position = pose.position;
        state_.euler = pose.euler;
        state_.wheelHeight = pose.wheelHeight;
        refreshTelemetry(DriverInput{});
    }

    void VehicleModel::placeAtSpeed(double forwardSpeed)
    {
        state_.bodyVelocity.x = forwardSpeed;
        // Start in the highest gear that is not already over the upshift speed.
        gearIndex_ = 0;
        for (int gear = 4; gear >= 0; --gear)
        {
            if (engineRpmInGear(forwardSpeed, params_, gear) <= params_.powertrain.upshiftRpm)
            {
                gearIndex_ = gear;
                break;
            }
        }
        // Each wheel rolls without slip at this speed: its spin is the speed divided by its radius.
        for (int corner = 0; corner < 4; ++corner)
        {
            state_.wheelSpin[corner] = forwardSpeed / axleFor(corner, params_).wheelRadius;
        }
        refreshTelemetry(DriverInput{});
    }

    void VehicleModel::setParameters(const VehicleParams &params)
    {
        validate(params);
        params_ = params;
        refreshTelemetry(DriverInput{});
    }

    void VehicleModel::setRoad(const Road &road)
    {
        road_ = road;
        refreshTelemetry(DriverInput{});
    }

    void VehicleModel::step(const DriverInput &input)
    {
        const double h = params_.timeStep;
        const StateArray start = pack(state_);
        const double startTime = state_.time;

        const auto rhs = [this, &input, startTime](double, const StateArray &y)
        {
            return evaluate(unpack(y, startTime), params_, road_, input, gearIndex_, shifting()).derivative;
        };
        const StateArray next = rk4Step(rhs, 0.0, h, start);

        for (double value : next)
        {
            if (!std::isfinite(value))
            {
                throw std::runtime_error("vehicle state became non-finite at t = " + std::to_string(startTime + h) + " s");
            }
        }

        // The wheel angle is the integral of the spin. It does not feed back into the physics; it is for drawing.
        const VehicleState before = state_;
        state_ = unpack(next, startTime + h);
        for (std::size_t c = 0; c < 4; ++c)
        {
            state_.wheelAngle[c] = before.wheelAngle[c] + 0.5 * (before.wheelSpin[c] + state_.wheelSpin[c]) * h;
        }

        // Automatic gearbox: shift up at the upshift speed, down at the downshift speed, one gear per step at most.
        if (params_.powertrain.enabled)
        {
            const Powertrain &pt = params_.powertrain;
            const double rpm = engineRpmInGear(state_.bodyVelocity.x, params_, gearIndex_);
            if (shiftTimer_ > 0.0)
            {
                shiftTimer_ = std::max(0.0, shiftTimer_ - h);
            }
            if (rpm > pt.upshiftRpm && gearIndex_ < 4)
            {
                ++gearIndex_;
                shiftTimer_ = pt.shiftInterruption;
            }
            else if (rpm < pt.downshiftRpm && gearIndex_ > 0)
            {
                --gearIndex_;
                shiftTimer_ = pt.shiftInterruption;
            }
        }
        refreshTelemetry(input);
    }

    void VehicleModel::refreshTelemetry(const DriverInput &input)
    {
        const Evaluation e = evaluate(state_, params_, road_, input, gearIndex_, shifting());
        const DriveState drive = computeDrive(state_, params_, input, gearIndex_, shifting());
        telemetry_.gear = gearIndex_ + 1;
        telemetry_.braking = input.brake > 0.05;
        telemetry_.engineRpm = 0.0;
        if (params_.powertrain.enabled)
        {
            telemetry_.engineRpm = drive.rpm;
        }
        telemetry_.engineTorque = drive.torque;
        telemetry_.driveForce = drive.totalForce;
        for (int corner = 0; corner < 4; ++corner)
        {
            telemetry_.corners[corner] = e.corners[corner].telemetry;
        }
        telemetry_.forwardSpeed = state_.bodyVelocity.x;
        telemetry_.lateralAccel = e.bodyAcceleration.y;
        telemetry_.longitudinalAccel = e.bodyAcceleration.x;
        telemetry_.verticalAccel = e.bodyAcceleration.z;
        telemetry_.roll = state_.euler.x;
        telemetry_.pitch = state_.euler.y;
        telemetry_.yaw = state_.euler.z;
        telemetry_.yawRate = state_.bodyRates.z;
    }

} // namespace vehicle
