#pragma once

// Program: a compiled motion (immutable, shared by every character that uses it); ProgramState: one character's
// clip times and parameter values.
//
//   anim::ProgramState state{program};
//   state.set("speed", 0.4f);
//   state.update(delta_seconds);   // advances every clip
//   state.evaluate(pose);          // runs the program; no allocation
//
// The program is a flat list of instructions over a small stack of poses (post-order: inputs first). Its skeleton
// and clips must outlive it; a state must not outlive its program.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

namespace detail {

enum class OpCode : std::uint8_t {
    Rest,            // push the rest pose
    Clip,            // push clip `slot` sampled at its time
    Blend,           // pop b, a; push blend(a, b)
    Additive,        // pop reference, layer, base; push base + (layer - reference)
    BlendSpaceBegin, // compute the weights of blend space `slot`
    SkipIfZero,      // when sample `sample` of blend space `slot` has no weight: reserve its stack entry, jump
    BlendSpace,      // pop the samples of blend space `slot`; push their weighted blend
};

struct Instruction {
    OpCode op = OpCode::Rest;
    std::uint16_t mask = 0xFFFF;         // 0xFFFF: no mask
    std::uint16_t weight_param = 0xFFFF; // 0xFFFF: constant weight
    std::uint32_t slot = 0;              // Clip: clip slot; BlendSpace*, SkipIfZero: blend space
    std::uint32_t sample = 0;            // SkipIfZero: sample index
    std::uint32_t jump = 0;              // SkipIfZero: the instruction after the sample's code
    float weight = 1.0f;
};

struct ClipSlot {
    const Clip* clip = nullptr;
    ClipOptions options;
    bool synced = false; // its time follows a synced blend space
};

} // namespace detail

class Program {
private:
    const Skeleton* skeleton_ = nullptr;
    std::vector<detail::Instruction> code_;
    std::vector<detail::ClipSlot> clip_slots_;
    std::vector<std::vector<float>> masks_;
    std::vector<detail::BlendSpaceDesc> blend_spaces_;
    std::vector<std::uint32_t> blend_space_offsets_; // first weight of each blend space in ProgramState::weights_
    std::size_t blend_space_weight_count_ = 0;
    std::vector<std::string> param_names_;
    std::vector<float> param_defaults_;
    std::size_t stack_depth_ = 0;

public:
    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    [[nodiscard]] std::size_t param_count() const noexcept { return param_names_.size(); }
    [[nodiscard]] std::string_view param_name(std::size_t index) const noexcept {
        BYTEE_ANIM_ASSERT(index < param_names_.size(), "parameter {} out of range [0, {})", index, param_names_.size());
        return param_names_[index];
    }
    [[nodiscard]] std::optional<Param> find_param(std::string_view name) const noexcept;

    // Clip nodes, in the order the program samples them.
    [[nodiscard]] std::size_t clip_count() const noexcept { return clip_slots_.size(); }
    [[nodiscard]] const Clip& clip(std::size_t slot) const noexcept {
        BYTEE_ANIM_ASSERT(slot < clip_slots_.size(), "clip slot {} out of range [0, {})", slot, clip_slots_.size());
        return *clip_slots_[slot].clip;
    }

    [[nodiscard]] std::size_t blend_space_count() const noexcept { return blend_spaces_.size(); }
    [[nodiscard]] std::size_t instruction_count() const noexcept { return code_.size(); }
    // Poses a state keeps for evaluation (the deepest nesting of the motion).
    [[nodiscard]] std::size_t stack_depth() const noexcept { return stack_depth_; }

private:
    friend class MotionBuilder;
    friend class ProgramState;
    Program() noexcept = default;
};

// A joint's movement over one update: translation and rotation deltas (in the joint's parent space).
struct JointDelta {
    math::Vec3 translation;
    math::Quat rotation;
};

class ProgramState {
private:
    const Program* program_;
    std::vector<float> clip_times_;
    std::vector<float> clip_advances_; // seconds each clip moved during the last update (signed, loops unwrapped)
    std::vector<JointDelta> delta_stack_;
    std::vector<std::array<std::uint32_t, 2>> range_stack_; // clip_weights: [first, end) clip slots per entry
    std::vector<float> params_;
    std::vector<Pose> stack_;
    std::vector<float> weights_;     // blend space weights, computed by BlendSpaceBegin
    std::vector<float> sync_phases_; // per blend space: position in the cycle, [0, 1) (synced spaces)

public:
    // Clip times at their start, parameters at their initial values. Allocates the pose stack once.
    explicit ProgramState(const Program& program);

    [[nodiscard]] const Program& program() const noexcept { return *program_; }

    void set(Param param, float value) noexcept;
    // False (and nothing changes) when the program has no parameter `name`.
    bool set(std::string_view name, float value) noexcept;
    [[nodiscard]] float get(Param param) const noexcept;

    // Seconds into clip `slot` (already wrapped).
    [[nodiscard]] float clip_time(std::size_t slot) const noexcept;
    // Seconds clip `slot` moved during the last update(): signed (backwards playback), loops unwrapped (a 0.4 s clip
    // advanced by 1 s reports 1).
    [[nodiscard]] float clip_advance(std::size_t slot) const noexcept;
    void set_clip_time(std::size_t slot, float seconds) noexcept;

    // Advances every clip by `seconds` times its speed, wrapped by its clip options. Clips of synced blend spaces
    // follow their space's cycle position, which advances at the weight-blended rate of its clips.
    void update(float seconds) noexcept;

    // A synced blend space's position in its cycle, [0, 1). Setting it moves its clips there at once.
    [[nodiscard]] float sync_phase(std::size_t space) const noexcept;
    void set_sync_phase(std::size_t space, float cycle) noexcept;
    // Runs the program into `pose` (the program's skeleton joint count; asserted). No allocation.
    void evaluate(Pose& pose) noexcept;
    // Clip times back to their start, parameters to their initial values.
    void reset() noexcept;

    // The weights blend space `index` gives its samples for the current parameter values (sum 1), into `weights`
    // (at least as many entries as samples; asserted). For tools and tests.
    void blend_space_weights(std::size_t index, std::span<float> weights) const noexcept;

    // How much each clip contributes to the pose for the current parameters, in [0, 1], into `weights` (one per clip
    // slot; asserted). Blends split between their inputs; masked blends and additive layers are layers: the base keeps
    // its weight, the layer gets the blend weight (scaled by the mask's largest weight). No allocation.
    void clip_weights(std::span<float> weights) noexcept;

    // `joint`'s movement during the last update(), combined through the program like the pose: each clip contributes
    // its own delta between its previous and current time (loops included), weighted by the blends. Root motion uses
    // it. No allocation.
    [[nodiscard]] JointDelta joint_delta(JointIndex joint) noexcept;

private:
    // Places the clips of synced blend space `space` at its cycle position.
    void apply_sync(std::size_t space) noexcept;
};

} // namespace bytee::anim
