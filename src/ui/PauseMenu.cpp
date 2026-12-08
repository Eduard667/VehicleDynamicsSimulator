#include "ui/PauseMenu.h"

#include <string>

#include "imgui.h"

namespace ui {
namespace {

using vehicle::VehicleParams;

// One slider: a label, a range, and how to read and write one value of the car settings.
struct SetupField {
    const char* label;
    float minimum;
    float maximum;
    const char* format;
    double (*read)(const VehicleParams&);
    void (*write)(VehicleParams&, double);
};

const SetupField kFields[] = {
    {"Body mass [kg]", 800.0f, 1600.0f, "%.0f",
     [](const VehicleParams& p) { return p.mass; },
     [](VehicleParams& p, double v) { p.mass = v; }},
    {"Front spring [N/m]", 15000.0f, 60000.0f, "%.0f",
     [](const VehicleParams& p) { return p.front.springStiffness; },
     [](VehicleParams& p, double v) { p.front.springStiffness = v; }},
    {"Rear spring [N/m]", 15000.0f, 60000.0f, "%.0f",
     [](const VehicleParams& p) { return p.rear.springStiffness; },
     [](VehicleParams& p, double v) { p.rear.springStiffness = v; }},
    {"Front damper [N·s/m]", 500.0f, 6000.0f, "%.0f",
     [](const VehicleParams& p) { return p.front.damperCoefficient; },
     [](VehicleParams& p, double v) { p.front.damperCoefficient = v; }},
    {"Rear damper [N·s/m]", 500.0f, 6000.0f, "%.0f",
     [](const VehicleParams& p) { return p.rear.damperCoefficient; },
     [](VehicleParams& p, double v) { p.rear.damperCoefficient = v; }},
    {"Tyre stiffness [N/m]", 120000.0f, 350000.0f, "%.0f",
     [](const VehicleParams& p) { return p.front.tyreStiffness; },
     [](VehicleParams& p, double v) {
         p.front.tyreStiffness = v;
         p.rear.tyreStiffness = v;
     }},
    {"Grip coefficient mu", 0.3f, 1.4f, "%.2f",
     [](const VehicleParams& p) { return p.gripCoefficient; },
     [](VehicleParams& p, double v) { p.gripCoefficient = v; }},
    {"Max drive force [N]", 2000.0f, 12000.0f, "%.0f",
     [](const VehicleParams& p) { return p.maxDriveForce; },
     [](VehicleParams& p, double v) { p.maxDriveForce = v; }},
    {"Max brake force [N]", 4000.0f, 20000.0f, "%.0f",
     [](const VehicleParams& p) { return p.maxBrakeForce; },
     [](VehicleParams& p, double v) { p.maxBrakeForce = v; }},
    {"Max steer angle [rad]", 0.1f, 0.7f, "%.2f",
     [](const VehicleParams& p) { return p.maxSteerAngle; },
     [](VehicleParams& p, double v) { p.maxSteerAngle = v; }},
};

}  // namespace

bool drawPauseMenu(game::Game& game) {
    bool quit = false;
    const ImVec2 centre(ImGui::GetIO().DisplaySize.x * 0.5f, ImGui::GetIO().DisplaySize.y * 0.5f);
    ImGui::SetNextWindowPos(centre, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(470.0f, 0.0f), ImGuiCond_Always);
    ImGui::Begin("Setup", nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_AlwaysAutoResize);

    ImGui::TextWrapped("The car stops while this menu is open. Changes apply at once, and the car settles to its new rest position.");
    ImGui::Separator();

    ImGui::PushItemWidth(-190.0f);
    int course = static_cast<int>(game.course());
    const char* courses[game::kCourseCount] = {
        game::courseName(game::Course::Full),
        game::courseName(game::Course::BumpyStraight),
        game::courseName(game::Course::FlatStraight),
        game::courseName(game::Course::LoopCircuit),
    };
    if (ImGui::Combo("Course", &course, courses, game::kCourseCount)) {
        game.setCourse(static_cast<game::Course>(course));
    }
    for (int i = 0; i < static_cast<int>(sizeof(kFields) / sizeof(kFields[0])); ++i) {
        const SetupField& field = kFields[i];
        vehicle::VehicleParams params = game.model().params();
        float value = static_cast<float>(field.read(params));
        ImGui::PushID(i);
        if (ImGui::SliderFloat(field.label, &value, field.minimum, field.maximum, field.format)) {
            field.write(params, value);
            const std::string error = game.applyParameters(params);
            if (!error.empty()) {
                ImGui::TextColored(ImVec4(0.9f, 0.3f, 0.25f, 1.0f), "Rejected: %s", error.c_str());
            }
        }
        ImGui::PopID();
    }
    ImGui::PopItemWidth();

    ImGui::Separator();
    if (ImGui::Button("Resume", ImVec2(120.0f, 0.0f))) {
        game.setPaused(false);
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset car", ImVec2(120.0f, 0.0f))) {
        game.reset();
    }
    ImGui::SameLine();
    if (ImGui::Button("Quit", ImVec2(120.0f, 0.0f))) {
        quit = true;
    }
    ImGui::End();
    return quit;
}

}  // namespace ui
