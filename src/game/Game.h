#pragma once

#include <deque>
#include <string>

#include "driving/DriverControls.h"
#include "vehicle/Road.h"
#include "vehicle/VehicleModel.h"

namespace game {

// The courses the car can drive on.
enum class Course { Full = 0, BumpyStraight = 1, FlatStraight = 2, LoopCircuit = 3 };
inline constexpr int kCourseCount = 4;

const char* courseName(Course course);
vehicle::Road makeCourse(Course course);

// Everything the window needs: the car, the driver's controls, the clock, distance travelled, the course,
// and a trail of recent positions for the minimap.
class Game {
public:
    Game(const vehicle::VehicleParams& params, Course course);

    // Advances the physics by the real time since the last frame, in fixed steps. Does nothing while paused.
    void update(double realSeconds, const driving::KeyState& keys);

    void reset();
    void setPaused(bool paused);
    bool paused() const noexcept { return paused_; }

    // Applies new vehicle settings while running. Returns an empty string on success.
    std::string applyParameters(const vehicle::VehicleParams& params);
    void setCourse(Course course);
    Course course() const noexcept { return course_; }

    // Distance along the course of the car, as a fraction of the course length (0 at the start, 1 at the end).
    double progress() const;

    const vehicle::VehicleModel& model() const noexcept { return model_; }
    const driving::DriverControls& controls() const noexcept { return controls_; }
    double elapsedSeconds() const noexcept { return elapsed_; }
    double distanceMetres() const noexcept { return distance_; }
    const std::deque<vehicle::Vec3>& trail() const noexcept { return trail_; }
    const std::string& lastError() const noexcept { return lastError_; }

private:
    void advanceOneStep(const driving::KeyState& keys);

    vehicle::VehicleModel model_;
    driving::DriverControls controls_;
    Course course_;
    bool paused_ = false;
    double accumulator_ = 0.0;
    double elapsed_ = 0.0;
    double distance_ = 0.0;
    int stepsSinceTrailSample_ = 0;
    std::deque<vehicle::Vec3> trail_;
    std::string lastError_;
};

}  // namespace game
