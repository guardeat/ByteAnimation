#include "hud.hpp"

#include <imgui.h>

namespace bytee::samples {

namespace {

void draw_crosshair() {
    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 center{io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f};
    ImDrawList* draw = ImGui::GetForegroundDrawList();
    constexpr ImU32 k_white = IM_COL32(255, 255, 255, 220);
    draw->AddCircle(center, 6.0f, k_white, 16, 2.0f);
}

} // namespace

void build_hud(const GameStats& stats, ThrowerOptions& options, float charge, bool mouse_captured) {
    draw_crosshair();
    ImGui::SetNextWindowPos({16, 16}, ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.55f);
    const ImGuiWindowFlags locked = mouse_captured ? ImGuiWindowFlags_NoInputs : ImGuiWindowFlags_None;
    ImGui::Begin("Ball Toss", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | locked);
    ImGui::Text("Hits: %d   knock-downs: %d   throws: %d", stats.hits, stats.knock_downs, stats.throws);
    ImGui::Text("Thrower hit: %d   balls: %zu", stats.thrower_hits, stats.balls);
    ImGui::ProgressBar(charge, {220.0f, 0.0f}, charge > 0.0f ? "charging" : "hold left click");
    ImGui::Separator();
    ImGui::Checkbox("Upper body layer (arms still while walking)", &options.upper_body_layer);
    ImGui::Checkbox("Torso follows the aim", &options.torso_follows_aim);
    ImGui::Checkbox("Loose arms (E)", &options.loose_arms);
    ImGui::Separator();
    ImGui::TextDisabled("Update %.2f ms (physics %.2f), worst %.2f ms", stats.update_ms, stats.physics_ms,
                        stats.worst_ms);
    if (mouse_captured) {
        ImGui::TextDisabled("Mouse: aim   Left: hold to wind up, release to throw   Right: heavy ball");
        ImGui::TextDisabled("WASD: move   Shift: run   E: loose arms   Esc: free the mouse (toggles)");
    } else {
        ImGui::TextColored({1.0f, 0.85f, 0.3f, 1.0f}, "Click the field to play");
    }
    ImGui::End();
}

} // namespace bytee::samples
