#include "vehicle/Tyre.h"

#include <algorithm>
#include <cmath>

namespace vehicle
{
    namespace
    {

        // Low-speed floor for the slip angle, in m/s. Without it the angle atan2(v_lat, |v_long|) is the ratio
        // of two numbers near zero at standstill, and the lateral force would flip sign between integrator stages.
        constexpr double kLowSpeedFloor = 0.5;

    } // namespace

    TyreOutput computeTyreForces(const TyreInput &input)
    {
        TyreOutput output;
        output.slipAngle = std::atan2(input.lateralSpeed, std::fabs(input.longitudinalSpeed) + kLowSpeedFloor);

        const double load = std::max(0.0, input.normalForce);
        const double limit = input.gripCoefficient * load;
        if (limit <= 0.0)
        {
            return output;
        }

        const double demandX = input.slipStiffness * input.slipRatio;
        const double demandY = input.cornerStiffness * output.slipAngle;
        const double combined = std::sqrt(demandX * demandX + demandY * demandY);
        if (combined < 1e-12)
        {
            return output;
        }

        const double magnitude = limit * std::tanh(combined / limit);
        output.longitudinalForce = magnitude * demandX / combined;
        output.lateralForce = -magnitude * demandY / combined;
        return output;
    }

} // namespace vehicle
