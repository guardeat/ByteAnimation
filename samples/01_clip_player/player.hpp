#pragma once

// Plays one character model: an anim::Character runs a program built here from the chosen clips (optionally blending
// a second clip on top), and every update derives what the scene draws (skin matrices, skeleton lines) and what the UI
// shows (contacts, an event log, timings).

#include "character_model.hpp"
#include "orbit_camera.hpp"
#include "scene_pass.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip.hpp>
#include <bytee/anim/jolt_world.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/math/mat.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace bytee::samples {

class Player {
public:
    // Settings read on every update; the UI edits them in place.
    struct Controls {
        float blend_weight = 0.5f;   // of the blended clip, when there is one
        bool smooth_switches = true; // inertialize clip / blend changes
        float halflife = 0.15f;
        float speed = 1.0f;
        bool playing = true;
        bool show_mesh = true;
        bool show_skeleton = true;
        float stiffness_scale = 1.0f; // scales the animation's stiffness: motor strength in physics mode
        bool look_at = false;         // the head follows a target circling the character (a look-at goal)
    };

private:
    CharacterModel model_;
    anim::Character animator_;
    std::unique_ptr<anim::Program> program_; // rebuilt when the clips, the sync or the loop mode change
    std::size_t clip_ = 0;
    std::optional<std::size_t> blend_clip_; // a second clip blended on top (a 1D blend space)
    bool sync_ = true;                      // keep the blended clips in phase (feet land together)
    bool loop_ = true;
    Controls controls_;

    anim::Pose pose_;                        // the animator's pose with the stiffness scale (reacting in physics mode)
    std::vector<math::Mat4> model_matrices_; // per skeleton joint
    std::vector<math::Mat4> joint_matrices_; // per skin joint
    std::vector<LineVertex> lines_;
    std::vector<std::string> event_log_; // recent events, newest last
    float clock_ = 0.0f;                 // seconds shown, for the event log
    double evaluate_microseconds_ = 0.0;
    float size_ = 1.0f; // height of the model's bounds, for framing and the ground grid
    math::Vec3 center_;
    // Physics mode: the character reacts (hits, falls, gets up) in its own small physics world (ground at y = 0).
    std::unique_ptr<anim::JoltWorld> world_;
    std::optional<anim::PhysicalCharacter> character_;
    float meters_per_unit_ = 1.0f;
    math::Mat4 placed_; // model space -> the scene (where the reactions put the character)

    std::optional<anim::GoalId> look_goal_; // models with a head (or neck) joint
    anim::JointIndex look_joint_ = 0;
    math::Vec3 facing_{0.0f, 0.0f, 1.0f}; // the model's forward in its rest pose (estimated)
    math::Vec3 look_target_;

public:
    // Plays the model's first clip (if it has clips) from the start.
    explicit Player(CharacterModel model);
    // The animator refers to the model's skeleton.
    Player(const Player&) = delete;
    Player& operator=(const Player&) = delete;

    [[nodiscard]] const CharacterModel& model() const noexcept { return model_; }
    [[nodiscard]] Controls& controls() noexcept { return controls_; }
    [[nodiscard]] const Controls& controls() const noexcept { return controls_; }

    // Clip selection: each change builds a new program, and the animator fades to it.
    [[nodiscard]] std::size_t clip_count() const noexcept { return model_.asset.clips.size(); }
    [[nodiscard]] const anim::Clip* current_clip() const noexcept;
    [[nodiscard]] std::size_t clip() const noexcept { return clip_; }
    [[nodiscard]] std::optional<std::size_t> blend_clip() const noexcept { return blend_clip_; }
    [[nodiscard]] bool sync() const noexcept { return sync_; }
    [[nodiscard]] bool loop() const noexcept { return loop_; }
    void play(std::size_t clip, std::optional<std::size_t> blend_clip);
    void set_sync(bool sync);
    void set_loop(bool loop);

    // The timeline. Seconds into the first clip; synced blends also scrub their shared cycle, in [0, 1]. Setters do
    // nothing before the first program plays (a model without clips).
    [[nodiscard]] bool is_playing_program() const noexcept { return animator_.state() != nullptr; }
    [[nodiscard]] bool scrubs_cycle() const noexcept { return is_playing_program() && blend_clip_ && sync_; }
    [[nodiscard]] float time() const noexcept;
    void set_time(float seconds) noexcept;
    [[nodiscard]] float cycle() const noexcept;
    void set_cycle(float cycle) noexcept;

    // Advances the animator (paused: no clip time passes, fades continue), applies the stiffness scale, simulates the
    // reactions (in physics mode), and computes model space, skin matrices, skeleton lines and the event log.
    void update(float seconds);

    // Physics mode: the character becomes a powered ragdoll that reacts (anim::PhysicalCharacter), its motors as strong
    // as the (scaled) stiffness; stop returns to plain animation. Hits come from the character's side, at its head.
    void start_physics();
    void stop_physics() noexcept;
    [[nodiscard]] bool has_physics() const noexcept { return character_.has_value(); }
    [[nodiscard]] const anim::PhysicalCharacter* physical() const noexcept {
        return character_ ? &*character_ : nullptr;
    }
    void hit(float speed); // changes the body's velocity by about `speed` (m/s): a stagger, or a knock-down
    void knock_down() noexcept;
    void get_up() noexcept;

    // Drawing data from the last update.
    [[nodiscard]] std::span<const math::Mat4> joint_matrices() const noexcept { return joint_matrices_; }
    [[nodiscard]] std::span<const LineVertex> lines() const noexcept { return lines_; }
    [[nodiscard]] std::span<const std::string> event_log() const noexcept { return event_log_; }
    [[nodiscard]] double evaluate_microseconds() const noexcept { return evaluate_microseconds_; }
    [[nodiscard]] float size() const noexcept { return size_; }
    [[nodiscard]] math::Vec3 center() const noexcept { return center_; }
    [[nodiscard]] bool can_look_at() const noexcept { return look_goal_.has_value(); }

private:
    void rebuild();
    [[nodiscard]] std::pair<const anim::Clip*, float> dominant_clip() const noexcept;
    void update_event_log();
    void update_lines();
    void add_look_goal();
    void update_look_goal();
    void update_physics(float seconds);
};

// Submits `player` (drawn with `mesh`, its model's) seen from `camera` to `pass`, for a target of the given aspect
// ratio.
void show_player(ScenePass& pass, MeshId mesh, const Player& player, const OrbitCamera& camera, float aspect);

} // namespace bytee::samples
