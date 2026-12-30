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
//   const anim::GoalId look = hero.goals().add(*anim::look_at_goal(skeleton, "head"));   // IK after the animation
//   hero.goals().look_at(look).target = camera_in_model_space;
//
// Programs and clips are shared and must outlive the character while it plays them; the character owns only its
// per-character state (clocks, parameters, poses, the inertializer). Clips played directly are compiled once and
// kept. update() does not allocate (play() and add_layer() may).

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/goals.hpp>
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
#include <utility>
#include <variant>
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

// A clip event was crossed (ClipEvent).
struct ClipEventCrossed {
    std::string_view name; // points into the clip
};
// A joint touched down (a foot landed).
struct ContactBegan {
    JointIndex joint = 0;
};
// A joint lifted off.
struct ContactEnded {
    JointIndex joint = 0;
};

struct CharacterEvent {
    std::variant<ClipEventCrossed, ContactBegan, ContactEnded> what;
    const Clip* clip = nullptr; // the clip it happened in
    float weight = 0.0f;        // how much the clip contributed when it happened
};

struct RootMotion {
    math::Vec3 translation; // movement during the last update, in the root motion joint's parent space
    math::Quat rotation;    // turn during the last update (reported, not extracted)
};

class Character {
public:
    // Events reported per update at most (the buffer is allocated once).
    static constexpr std::size_t k_max_events = 64;

private:
    struct Layer {
        std::string name;
        std::unique_ptr<ProgramState> state; // stable address: layer_state() hands out references
        LayerOptions options;
    };

    // A program compiled for a clip played directly, kept for the next play() of the same clip.
    struct ClipProgram {
        const Clip* clip = nullptr;
        std::unique_ptr<Program> program; // stable address: the playing state points to it
    };

    const Skeleton* skeleton_;
    CharacterOptions options_;
    std::optional<JointIndex> root_joint_;
    std::optional<ProgramState> state_; // the base motion; none before the first play()
    std::vector<ClipProgram> clip_programs_;
    std::vector<Layer> layers_;
    Inertializer inertia_;
    Goals goals_;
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

    // Characters move (cached programs and layer states live on the heap); copying one would duplicate its
    // per-character state and is not supported.
    Character(const Character&) = delete;
    Character& operator=(const Character&) = delete;
    Character(Character&&) noexcept;
    Character& operator=(Character&&) noexcept;
    ~Character();

    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    // Plays `program` from its start; the jump from the current pose fades out. ErrorCode::InvalidArgument for a
    // program of another skeleton.
    [[nodiscard]] Result<void> play(const Program& program);
    // Plays `clip` (built for this skeleton) the same way; compiled once per clip and kept.
    [[nodiscard]] Result<void> play(const Clip& clip);

    // Sets a parameter on the playing program and every layer that has it; false when none does.
    bool set(std::string_view param, float value) noexcept;

    // Adds a layer over the base motion (in order of addition). ErrorCode::InvalidArgument for a program of another
    // skeleton or a mask of the wrong size.
    [[nodiscard]] Result<LayerId> add_layer(std::string name, const Program& program, LayerOptions options = {});
    // The layer added as `name` (the first, when several share it).
    [[nodiscard]] std::optional<LayerId> find_layer(std::string_view name) const noexcept;
    void set_layer_weight(LayerId layer, float weight) noexcept;
    [[nodiscard]] ProgramState& layer_state(LayerId layer) noexcept;

    // Seconds until half of a play() jump has faded (> 0; asserted).
    void set_halflife(float halflife) noexcept {
        BYTEE_ANIM_ASSERT(halflife > 0.0f, "halflife {} is not positive", halflife);
        options_.halflife = halflife;
    }

    // Multiplies how fast the clips advance (negative plays backwards); fades still run in real time.
    void set_playback_rate(float rate) noexcept { playback_rate_ = rate; }

    // Goals (IK) solved after the animation and its fades, in order of addition: targets are reached exactly.
    [[nodiscard]] Goals& goals() noexcept { return goals_; }
    [[nodiscard]] const Goals& goals() const noexcept { return goals_; }

    // Advances `seconds`: clocks, pose, layers, root motion, the fade, goals and events. No allocation.
    void update(float seconds) noexcept;

    [[nodiscard]] const Pose& pose() const noexcept { return pose_; }
    // Events crossed during the last update (cleared by the next one; at most k_max_events per update).
    [[nodiscard]] std::span<const CharacterEvent> events() const noexcept { return events_; }
    [[nodiscard]] const RootMotion& root_motion() const noexcept { return root_motion_; }
    // What extract_root_motion took out of the pose during the last update, in model space: move the character by it,
    // scaled and turned like the model, and the feet stay where they are. Zero when nothing is extracted.
    [[nodiscard]] math::Vec3 extracted_motion() const noexcept;
    [[nodiscard]] bool is_fading() const noexcept { return inertia_.is_active(); }

    // The playing program's state (advanced control: clip times, sync phases); null before the first play().
    [[nodiscard]] ProgramState* state() noexcept { return state_ ? &*state_ : nullptr; }
    [[nodiscard]] const ProgramState* state() const noexcept { return state_ ? &*state_ : nullptr; }
    [[nodiscard]] const Program* program() const noexcept { return state_ ? &state_->program() : nullptr; }

private:
    [[nodiscard]] Layer& layer(LayerId id) noexcept;
    void update_base(float clip_seconds) noexcept;
    void update_layers(float clip_seconds) noexcept;
    void extract_root_motion() noexcept;
    void collect_events() noexcept;
    void collect_clip_events(std::size_t slot, float weight) noexcept;
    void report(const CharacterEvent& event) noexcept;
};

} // namespace bytee::anim
