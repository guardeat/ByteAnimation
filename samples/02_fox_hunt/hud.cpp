#include "hud.hpp"

#include <imgui.h>

namespace bytee::samples {

void build_hud(const GameStats& stats, bool mouse_captured) {
    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 center{io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f};
    ImDrawList* draw = ImGui::GetForegroundDrawList();
    constexpr ImU32 k_white = IM_COL32(255, 255, 255, 220);
    constexpr float k_gap = 4.0f;
    constexpr float k_arm = 10.0f;
    draw->AddLine({center.x - k_gap - k_arm, center.y}, {center.x - k_gap, center.y}, k_white, 2.0f);
    draw->AddLine({center.x + k_gap, center.y}, {center.x + k_gap + k_arm, center.y}, k_white, 2.0f);
    draw->AddLine({center.x, center.y - k_gap - k_arm}, {center.x, center.y - k_gap}, k_white, 2.0f);
    draw->AddLine({center.x, center.y + k_gap}, {center.x, center.y + k_gap + k_arm}, k_white, 2.0f);

    ImGui::SetNextWindowPos({16, 16}, ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.55f);
    ImGui::Begin("Fox Hunt", nullptr,
                 ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoInputs);
    ImGui::Text("Foxes: %d", stats.kills);
    const int accuracy = stats.shots > 0 ? 100 * stats.kills / stats.shots : 0;
    ImGui::Text("Shots: %d (%d%% hit)", stats.shots, accuracy);
    ImGui::Text("Time: %.0f s", static_cast<double>(stats.seconds));
    ImGui::TextDisabled("Update %.2f ms (animation %.2f, physics %.2f, spawning %.2f)", stats.last.total(),
                        stats.last.animation, stats.last.physics, stats.last.spawning);
    ImGui::TextDisabled("Worst %.2f ms (spawning %.2f), %zu bodies", stats.worst.total(), stats.worst.spawning,
                        stats.bodies);
    ImGui::Separator();
    if (mouse_captured) {
        ImGui::TextDisabled("Mouse: aim   Left click: shoot");
        ImGui::TextDisabled("WASD: move   Shift: run   Esc: free the mouse");
    } else {
        ImGui::TextColored({1.0f, 0.85f, 0.3f, 1.0f}, "Click to play");
    }
    ImGui::End();
}

} // namespace bytee::samples
