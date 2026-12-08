#include "game/Game.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace game
{
    namespace
    {

        // A real frame longer than this is clamped, so a stall (e.g. dragging the window) cannot make the car leap.
        constexpr double kMaxFrameSeconds = 0.05;
        // The minimap trail gets a point every 50 steps (every 0.05 s).
        constexpr int kTrailEverySteps = 50;
        constexpr std::size_t kTrailLength = 1200; // 60 s of driving
        constexpr int kMaxStepsPerFrame = 200;

    } // namespace

    const char *courseName(Course course)
    {
        if (course == Course::Full)
        {
            return "Full course";
        }
        if (course == Course::BumpyStraight)
        {
            return "Bumpy straight";
        }
        if (course == Course::LoopCircuit)
        {
            return "Loop circuit";
        }
        return "Flat straight";
    }

    vehicle::Road makeCourse(Course course)
    {
        if (course == Course::Full)
        {
            return vehicle::Road::defaultCourse();
        }
        if (course == Course::BumpyStraight)
        {
            return vehicle::Road::bumpyStraight(300.0);
        }
        if (course == Course::LoopCircuit)
        {
            return vehicle::Road::loopCircuit();
        }
        return vehicle::Road::flatStraight(800.0);
    }

    Game::Game(const vehicle::VehicleParams &params, Course course)
        : model_(params, makeCourse(course), 0.0, 0.0, 0.0), course_(course)
    {
        trail_.push_back(model_.state().position);
    }

    void Game::update(double realSeconds, const driving::KeyState &keys)
    {
        if (paused_)
        {
            accumulator_ = 0.0;
            return;
        }

        accumulator_ += std::min(realSeconds, kMaxFrameSeconds);
        const double h = model_.params().timeStep;
        int steps = 0;
        while (accumulator_ >= h && steps < kMaxStepsPerFrame)
        {
            advanceOneStep(keys);
            accumulator_ -= h;
            ++steps;
        }
        if (steps == kMaxStepsPerFrame)
        {
            accumulator_ = 0.0; // fell far behind; drop the backlog rather than spiral
        }
    }

    void Game::advanceOneStep(const driving::KeyState &keys)
    {
        const double h = model_.params().timeStep;
        controls_.update(keys, h);

        try
        {
            model_.step(controls_.input());
        }
        catch (const std::runtime_error &error)
        {
            // Numerical failure: report it and put the car back at the start.
            lastError_ = error.what();
            reset();
            return;
        }

        elapsed_ += h;
        distance_ += std::fabs(model_.state().bodyVelocity.x) * h;

        ++stepsSinceTrailSample_;
        if (stepsSinceTrailSample_ >= kTrailEverySteps)
        {
            stepsSinceTrailSample_ = 0;
            trail_.push_back(model_.state().position);
            if (trail_.size() > kTrailLength)
            {
                trail_.pop_front();
            }
        }
    }

    void Game::reset()
    {
        model_.reset();
        controls_.reset();
        accumulator_ = 0.0;
        elapsed_ = 0.0;
        distance_ = 0.0;
        stepsSinceTrailSample_ = 0;
        lastError_.clear();
        trail_.clear();
        trail_.push_back(model_.state().position);
    }

    void Game::setPaused(bool paused)
    {
        paused_ = paused;
        accumulator_ = 0.0;
    }

    std::string Game::applyParameters(const vehicle::VehicleParams &params)
    {
        try
        {
            model_.setParameters(params);
        }
        catch (const std::invalid_argument &error)
        {
            return error.what();
        }
        return std::string();
    }

    void Game::setCourse(Course course)
    {
        course_ = course;
        model_.setRoad(makeCourse(course));
        reset();
    }

    double Game::progress() const
    {
        const vehicle::RoadProjection where = model_.road().project(model_.state().position.x, model_.state().position.y);
        const double fraction = where.s / model_.road().length();
        return std::clamp(fraction, 0.0, 1.0);
    }

} // namespace game
