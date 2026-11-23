#pragma once

// Character: one animated character, the easy way in.
//
//   anim::Character hero{skeleton, {.root_motion_joint = "hips"}};
//   hero.play(locomotion);              // a Program (or a Clip): switches at once, the jump fades (inertialization)
//   hero.set("speed", 2.5f);
//   hero.add_layer("wave", wave_program, {.weight = 1.0f, .mask = upper_body});
//   // every frame:
//   hero.update(dt);
//   draw(hero.pose());
//   for (const anim::CharacterEvent& event : hero.events()) { ... }   // clip events, foot contacts
//   move_entity(hero.root_motion().translation);
//
// Programs and clips are shared and must outlive the character while it plays them; the character owns only its
// per-character state (clocks, parameters, poses, the inertializer). Clips played directly are compiled once and
// kept. update() does not allocate (play() and add_layer() may).

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/inertializer.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/anim/skeleton.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

struct CharacterOptions {
    // The joint whose movement becomes root motion (usually the hips or a root node). Empty: no root motion.
    std::string root_motion_joint;
    // With root motion: remove the joint's horizontal (x, z) translation from the pose, so the game moves the
    // character instead of the animation drifting away from it.
    bool extract_root_motion = true;
    // Seconds until half of a play() jump has faded.
    float halflife = k_default_inertialization_halflife;
    // Events and contacts come from clips contributing more than this weight; when none does, from the heaviest.
    float event_weight_threshold = 0.5f;
};

struct LayerOptions {
    float weight = 1.0f;
    std::vector<float> mask; // per joint weights in [0, 1]; empty: the whole skeleton
    bool additive = false;   // add the layer's difference from the rest pose instead of blending toward it
};

enum class CharacterEventKind : std::uint8_t {
    Clip,         // a clip event was crossed (ClipEvent)
    ContactBegin, // a joint touched down (a foot landed)
    ContactEnd,   // a joint lifted off
};

struct CharacterEvent {
    CharacterEventKind kind = CharacterEventKind::Clip;
    std::string_view name;          // Clip: the event's name (points into the clip)
    JointIndex joint = k_no_parent; // ContactBegin / ContactEnd: the joint
    const Clip* clip = nullptr;
    float weight = 0.0f; // how much the clip contributed when it happened
};

struct RootMotion {
    math::Vec3 translation; // movement during the last update, in the root motion joint's parent space
    math::Quat rotation;    // turn during the last update (reported, not extracted)
};

class Character {
public:
    using LayerId = std::size_t;

private:
    struct Layer {
        std::string name;
        const Program* program = nullptr;
        std::unique_ptr<ProgramState> state;
        LayerOptions options;
    };

    const Skeleton* skeleton_;
    CharacterOptions options_;
    std::optional<JointIndex> root_joint_;
    const Program* program_ = nullptr;
    std::unique_ptr<ProgramState> state_;
    std::vector<std::unique_ptr<Program>> clip_programs_; // programs compiled for clips played directly
    std::vector<const Clip*> clip_program_sources_;
    std::vector<Layer> layers_;
    Inertializer inertia_;
    Pose pose_;
    Pose layer_pose_;
    Pose rest_pose_;
    std::vector<float> clip_weights_;
    std::vector<CharacterEvent> events_;
    RootMotion root_motion_;
    float playback_rate_ = 1.0f;
    bool switched_ = false;

public:
    // The rest pose, no motion. `options.root_motion_joint` must name a joint of `skeleton` (asserted).
    explicit Character(const Skeleton& skeleton, CharacterOptions options = {});

    Character(const Character&) = delete;
    Character& operator=(const Character&) = delete;

    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    // Plays `program` from its start; the jump from the current pose fades out. ErrorCode::InvalidArgument for a
    // program of another skeleton.
    Result<void> play(const Program& program);
    // Plays `clip` (built for this skeleton) the same way; compiled once per clip and kept.
    Result<void> play(const Clip& clip);

    // Sets a parameter on the playing program and every layer that has it; false when none does.
    bool set(std::string_view param, float value) noexcept;

    // Adds a layer over the base motion (in order of addition). ErrorCode::InvalidArgument for a program of another
    // skeleton or a mask of the wrong size.
    Result<LayerId> add_layer(std::string name, const Program& program, LayerOptions options = {});
    void set_layer_weight(LayerId layer, float weight) noexcept;
    [[nodiscard]] ProgramState& layer_state(LayerId layer) noexcept;

    // Seconds until half of a play() jump has faded (> 0; asserted).
    void set_halflife(float halflife) noexcept {
        BYTEE_ANIM_ASSERT(halflife > 0.0f, "halflife {} is not positive", halflife);
        options_.halflife = halflife;
    }

    // Multiplies how fast the clips advance (negative plays backwards); fades still run in real time.
    void set_playback_rate(float rate) noexcept { playback_rate_ = rate; }

    // Advances `seconds`: clocks, pose, layers, the fade, root motion and events. No allocation.
    void update(float seconds) noexcept;

    [[nodiscard]] const Pose& pose() const noexcept { return pose_; }
    // Events crossed during the last update (cleared by the next one; at most 64 per update).
    [[nodiscard]] std::span<const CharacterEvent> events() const noexcept { return events_; }
    [[nodiscard]] const RootMotion& root_motion() const noexcept { return root_motion_; }
    [[nodiscard]] bool is_fading() const noexcept { return inertia_.is_active(); }

    // The playing program's state (advanced control: clip times, sync phases); null before the first play().
    [[nodiscard]] ProgramState* state() noexcept { return state_.get(); }
    [[nodiscard]] const ProgramState* state() const noexcept { return state_.get(); }
    [[nodiscard]] const Program* program() const noexcept { return program_; }

private:
    void collect_events();
};

} // namespace bytee::anim
