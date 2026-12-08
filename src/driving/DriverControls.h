#pragma once

#include "vehicle/VehicleModel.h"

namespace driving
{

    // Which driving keys are held down right now.
    struct KeyState
    {
        bool throttle = false;
        bool brake = false;
        bool steerLeft = false;
        bool steerRight = false;
    };

    // Moves `current` towards `target` by at most `maxChange`, and never past the target.
    double approach(double current, double target, double maxChange);

    // Smooths the keyboard into throttle, brake and steering values, as a pedal or a wheel would.
    //   throttle and brake rise at a fixed rate and fall back faster when released.
    //   steering moves at a fixed rate towards the held direction, and returns to centre faster.
    class DriverControls
    {
    public:
        // Advances the controls by one physics step of length dt seconds.
        void update(const KeyState &keys, double dt);
        void reset();

        vehicle::DriverInput input() const;

    private:
        double throttle_ = 0.0;
        double brake_ = 0.0;
        double steer_ = 0.0;
    };

} // namespace driving
