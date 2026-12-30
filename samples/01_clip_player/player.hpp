#pragma once

// Plays one character model: the chosen clips (ClipPlayback), an optional look-at goal (LookAt) and an optional
// physics mode (PhysicsMode); every update derives what the scene draws (skin matrices, skeleton lines) and what the
// UI shows (contacts, an event log, timings).

#include "clip_playback.hpp"
#include "event_log.hpp"
#include "look_at.hpp"
#include "orbit_camera.hpp"
#include "physics_mode.hpp"

#include <bytee/anim/clip.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/render/camera.hpp>
#include <bytee/render/frame.hpp>
#include <bytee/samples/backdrop.hpp>
#include <bytee/samples/character_model.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <string>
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
    ClipPlayback playback_; // refers to the model's skeleton and clips
    Controls controls_;
    std::optional<LookAt> look_at_; // models with a head (or neck) joint
    std::optional<PhysicsMode> physics_;

    anim::Pose pose_;                        // the animation's pose with the stiffness scale (reacting in physics mode)
    std::vector<math::Mat4> model_matrices_; // per skeleton joint
    std::vector<math::Mat4> joint_matrices_; // per skin joint
    math::Mat4 placed_;                      // model space -> the scene (where the reactions put the character)
    std::vector<render::LineVertex> lines_;
    EventLog event_log_;
    float clock_ = 0.0f; // seconds shown, for the event log and the look-at target
    double evaluate_microseconds_ = 0.0;
    float size_ = 1.0f; // height of the model's bounds, for framing and the ground grid
    math::Vec3 center_;
    float meters_per_unit_ = 1.0f;
    math::Vec3 facing_{0.0f, 0.0f, 1.0f}; // the model's forward in its rest pose (estimated)

public:
    // Plays the model's first clip (if it has clips) from the start.
    explicit Player(CharacterModel model);
    // The playback refers to the model.
    Player(const Player&) = delete;
    Player& operator=(const Player&) = delete;

    [[nodiscard]] const CharacterModel& model() const noexcept { return model_; }
    [[nodiscard]] Controls& controls() noexcept { return controls_; }
    [[nodiscard]] const Controls& controls() const noexcept { return controls_; }

    // Clip selection: each change builds a new program, and the animator fades to it.
    [[nodiscard]] std::size_t clip_count() const noexcept { return playback_.clip_count(); }
    [[nodiscard]] const anim::Clip* current_clip() const noexcept { return playback_.current_clip(); }
    [[nodiscard]] std::size_t clip() const noexcept { return playback_.clip(); }
    [[nodiscard]] std::optional<std::size_t> blend_clip() const noexcept { return playback_.blend_clip(); }
    [[nodiscard]] bool sync() const noexcept { return playback_.sync(); }
    [[nodiscard]] bool loop() const noexcept { return playback_.loop(); }
    void play(std::size_t clip, std::optional<std::size_t> blend_clip) { playback_.play(clip, blend_clip); }
    void set_sync(bool sync) { playback_.set_sync(sync); }
    void set_loop(bool loop) { playback_.set_loop(loop); }

    // The timeline. Seconds into the first clip; synced blends also scrub their shared cycle, in [0, 1]. Setters do
    // nothing before the first program plays (a model without clips).
    [[nodiscard]] bool is_playing_program() const noexcept { return playback_.is_playing(); }
    [[nodiscard]] bool scrubs_cycle() const noexcept {
        return playback_.is_playing() && playback_.blend_clip() && playback_.sync();
    }
    [[nodiscard]] float time() const noexcept { return playback_.time(); }
    void set_time(float seconds) noexcept { playback_.set_time(seconds); }
    [[nodiscard]] float cycle() const noexcept { return playback_.cycle(); }
    void set_cycle(float cycle) noexcept { playback_.set_cycle(cycle); }

    // Advances the animator (paused: no clip time passes, fades continue), applies the stiffness scale, simulates the
    // reactions (in physics mode), and computes model space, skin matrices, skeleton lines and the event log.
    void update(float seconds);

    // Physics mode: the character becomes a powered ragdoll that reacts (anim::PhysicalCharacter), its motors as strong
    // as the (scaled) stiffness; stop returns to plain animation. Hits come from the character's side, at its head.
    void start_physics();
    void stop_physics() noexcept;
    [[nodiscard]] bool has_physics() const noexcept { return physics_.has_value(); }
    [[nodiscard]] const anim::PhysicalCharacter* physical() const noexcept {
        return physics_ ? &physics_->character() : nullptr;
    }
    void hit(float speed); // changes the body's velocity by about `speed` (m/s): a stagger, or a knock-down
    void knock_down() noexcept;
    void get_up() noexcept;

    // Drawing data from the last update.
    [[nodiscard]] std::span<const math::Mat4> joint_matrices() const noexcept { return joint_matrices_; }
    [[nodiscard]] std::span<const render::LineVertex> lines() const noexcept { return lines_; }
    [[nodiscard]] std::span<const std::string> event_log() const noexcept { return event_log_.lines(); }
    [[nodiscard]] double evaluate_microseconds() const noexcept { return evaluate_microseconds_; }
    [[nodiscard]] float size() const noexcept { return size_; }
    [[nodiscard]] math::Vec3 center() const noexcept { return center_; }
    [[nodiscard]] bool can_look_at() const noexcept { return look_at_.has_value(); }

private:
    void frame_joints();
    void update_lines();
};

// How a player's model is drawn.
struct PlayerLook {
    render::MeshId mesh; // its model's
    render::MaterialId material;
};

// Adds `player` and what is around it to `frame`, and returns the camera that sees it from `orbit`.
[[nodiscard]] render::Camera show_player(render::Frame& frame, const Backdrop& backdrop, const PlayerLook& look,
                                         const Player& player, const OrbitCamera& orbit);

} // namespace bytee::samples
