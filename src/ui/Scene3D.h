#pragma once

#include "imgui.h"
#include "vehicle/VehicleModel.h"

namespace ui
{

    // The cameras the player can switch between.
    enum class CameraMode
    {
        Chase = 0,
        SideLeft = 1,
        SideRight = 2,
        TopDown = 3,
        Cabin = 4,
        Orbit = 5
    };
    inline constexpr int kCameraModeCount = 6;
    const char *cameraName(CameraMode mode);

    // The free orbit camera: an angle around the car (relative to its heading), a height angle, and a distance.
    struct OrbitView
    {
        double azimuth = 3.14159265358979323846; // starts behind the car
        double elevation = 0.25;                 // radians above the horizon
        double distance = 12.0;                  // metres from the car
    };

    // Draws the road, the car and its wheels into the rectangle, seen from the chosen camera.
    //
    // This is a software projection onto an ImGui draw list. Faces are sorted by depth (painter's algorithm).
    // It is a stylised view, not a real-time renderer.
    void drawWorld(ImDrawList *drawList, ImVec2 origin, ImVec2 size, const vehicle::VehicleModel &car,
                   CameraMode mode, const OrbitView &orbit);

} // namespace ui
