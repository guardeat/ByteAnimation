#include "player_ui.hpp"

#include <algorithm>
#include <imgui.h>
#include <string>

namespace bytee::samples {

namespace {

std::string clip_name(const Player& player, std::size_t clip) {
    return std::string{player.model().asset.clips[clip].name()};
}

// Returns the index of a model to switch to, if one was picked.
std::optional<std::size_t> model_section(const Player& player, std::span<const ModelChoice> models,
                                         std::size_t current_model) {
    std::optional<std::size_t> switch_to;
    if (ImGui::BeginCombo("Model", models[current_model].name.c_str())) {
        for (std::size_t i = 0; i < models.size(); ++i) {
            if (ImGui::Selectable(models[i].name.c_str(), i == current_model) && i != current_model) {
                switch_to = i;
            }
        }
        ImGui::EndCombo();
    }
    const CharacterModel& model = player.model();
    ImGui::Text("%zu joints, %zu skinned, %zu vertices, %zu clips", model.asset.skeleton.joint_count(),
                model.asset.skins[0].joints.size(), model.mesh.vertices.size(), model.asset.clips.size());
    return switch_to;
}

// The clip and the clip blended on top. Selecting a clip again restarts it (with a fade).
void clip_selection(Player& player) {
    if (ImGui::BeginCombo("Clip", clip_name(player, player.clip()).c_str())) {
        for (std::size_t i = 0; i < player.clip_count(); ++i) {
            if (ImGui::Selectable(clip_name(player, i).c_str(), i == player.clip())) {
                player.play(i, player.blend_clip());
            }
        }
        ImGui::EndCombo();
    }
    const std::string blend_label = player.blend_clip() ? clip_name(player, *player.blend_clip()) : "(none)";
    if (ImGui::BeginCombo("Blend with", blend_label.c_str())) {
        if (ImGui::Selectable("(none)", !player.blend_clip())) {
            player.play(player.clip(), std::nullopt);
        }
        for (std::size_t i = 0; i < player.clip_count(); ++i) {
            if (ImGui::Selectable(clip_name(player, i).c_str(), player.blend_clip() == i)) {
                player.play(player.clip(), i);
            }
        }
        ImGui::EndCombo();
    }
    if (player.blend_clip()) {
        ImGui::SetNextItemWidth(200.0f);
        ImGui::SliderFloat("Blend", &player.controls().blend_weight, 0.0f, 1.0f, "%.2f");
        ImGui::SameLine();
        if (bool sync = player.sync(); ImGui::Checkbox("Sync", &sync)) {
            player.set_sync(sync);
        }
    }
}

// Play / pause, loop, speed and the timeline: drag to scrub (pauses playback). Synced blends scrub their shared cycle.
void playback(Player& player, const anim::Clip& clip) {
    Player::Controls& controls = player.controls();
    if (ImGui::Button(controls.playing ? "Pause" : "Play")) {
        controls.playing = !controls.playing;
    }
    ImGui::SameLine();
    if (bool loop = player.loop(); ImGui::Checkbox("Loop", &loop)) {
        player.set_loop(loop);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(140.0f);
    ImGui::SliderFloat("Speed", &controls.speed, -2.0f, 2.0f, "%.2fx");
    ImGui::SetNextItemWidth(360.0f);
    if (player.scrubs_cycle()) {
        if (float cycle = player.cycle(); ImGui::SliderFloat("Cycle", &cycle, 0.0f, 1.0f, "%.3f")) {
            player.set_cycle(cycle);
            controls.playing = false;
        }
    } else if (player.is_playing_program()) {
        if (float time = player.time();
            ImGui::SliderFloat("Time", &time, 0.0f, std::max(clip.duration(), 1e-3f), "%.3f s")) {
            player.set_time(time);
            controls.playing = false;
        }
    }
    ImGui::Text("%.3f / %.3f s", static_cast<double>(player.time()), static_cast<double>(clip.duration()));
}

const char* state_name(anim::ReactionState state) {
    switch (state) {
    case anim::ReactionState::Animated: return "animated";
    case anim::ReactionState::Falling: return "falling";
    case anim::ReactionState::Lying: return "lying";
    case anim::ReactionState::GettingUp: return "getting up";
    }
    return "";
}

// Physics mode: hits, knock-downs and getting up (anim::PhysicalCharacter), and the motor strength.
void physics_section(Player& player) {
    Player::Controls& controls = player.controls();
    ImGui::SeparatorText("Physics");
    bool physics = player.has_physics();
    if (ImGui::Checkbox("Reactions", &physics)) {
        if (physics) {
            player.start_physics();
        } else {
            player.stop_physics();
        }
    }
    if (const anim::PhysicalCharacter* reactions = player.physical()) {
        ImGui::SameLine();
        const bool lying = reactions->state() == anim::ReactionState::Lying;
        ImGui::TextDisabled("%s%s", state_name(reactions->state()),
                            lying ? (reactions->facing() == anim::Facing::Up ? " (face up)" : " (face down)") : "");
        if (ImGui::Button("Hit")) {
            player.hit(0.3f);
        }
        ImGui::SameLine();
        if (ImGui::Button("Knock down")) {
            player.knock_down();
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(!lying);
        if (ImGui::Button("Get up")) {
            player.get_up();
        }
        ImGui::EndDisabled();
    }
    ImGui::SetNextItemWidth(200.0f);
    ImGui::SliderFloat("Stiffness", &controls.stiffness_scale, 0.0f, 1.0f, "%.2f");
}

void view_section(Player& player) {
    Player::Controls& controls = player.controls();
    ImGui::SeparatorText("View");
    ImGui::Checkbox("Mesh", &controls.show_mesh);
    ImGui::SameLine();
    ImGui::Checkbox("Skeleton", &controls.show_skeleton);
    if (player.can_look_at()) {
        ImGui::Checkbox("Look at (IK)", &controls.look_at);
    }
    ImGui::TextDisabled("Bones: orange holds the pose, blue is limp, green feet are planted.");
}

} // namespace

std::optional<std::size_t> build_player_ui(Player& player, std::span<const ModelChoice> models,
                                           std::size_t current_model) {
    ImGui::SetNextWindowPos({16, 16}, ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.6f);
    ImGui::Begin("ByteAnimation", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove);

    const std::optional<std::size_t> switch_to = model_section(player, models, current_model);
    if (player.current_clip() != nullptr) {
        ImGui::SeparatorText("Clip");
        clip_selection(player);
        playback(player, *player.current_clip()); // the clip may have changed
    }

    Player::Controls& controls = player.controls();
    ImGui::Checkbox("Smooth switches", &controls.smooth_switches);
    if (controls.smooth_switches) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(140.0f);
        ImGui::SliderFloat("Half-life", &controls.halflife, 0.02f, 0.5f, "%.2f s");
    }

    physics_section(player);
    view_section(player);

    ImGui::SeparatorText("Events");
    for (const std::string& line : player.event_log()) {
        ImGui::TextUnformatted(line.c_str());
    }

    const ImGuiIO& io = ImGui::GetIO();
    ImGui::Separator();
    ImGui::Text("Character update + model space + skin: %.1f us", player.evaluate_microseconds());
    ImGui::Text("%.2f ms (%.0f FPS)", static_cast<double>(1000.0f / io.Framerate), static_cast<double>(io.Framerate));
    ImGui::TextDisabled("Drag: orbit   W / S: zoom");
    ImGui::End();
    return switch_to;
}

} // namespace bytee::samples
