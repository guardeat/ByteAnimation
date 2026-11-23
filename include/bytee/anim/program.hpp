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
#include <bytee/anim/detail/clip_clocks.hpp>
#include <bytee/anim/detail/slot_range.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace bytee::anim {

namespace detail {
struct ProgramData;
} // namespace detail

class Program {
private:
    std::unique_ptr<const detail::ProgramData> data_;

public:
    Program(Program&&) noexcept;
    Program& operator=(Program&&) noexcept;
    ~Program();

    [[nodiscard]] const Skeleton& skeleton() const noexcept;

    [[nodiscard]] std::size_t param_count() const noexcept;
    [[nodiscard]] std::string_view param_name(std::size_t index) const noexcept;
    [[nodiscard]] std::optional<Param> find_param(std::string_view name) const noexcept;

    // Clip nodes, in the order the program samples them.
    [[nodiscard]] std::size_t clip_count() const noexcept;
    [[nodiscard]] const Clip& clip(std::size_t slot) const noexcept;

    [[nodiscard]] std::size_t blend_space_count() const noexcept;
    [[nodiscard]] std::size_t instruction_count() const noexcept;
    // Poses a state keeps for evaluation (the deepest nesting of the motion).
    [[nodiscard]] std::size_t stack_depth() const noexcept;

private:
    // MotionBuilder::compile creates programs; ProgramState runs their instructions and tables.
    friend class MotionBuilder;
    friend class ProgramState;
    explicit Program(std::unique_ptr<const detail::ProgramData> data) noexcept;
    [[nodiscard]] const detail::ProgramData& data() const noexcept { return *data_; }
};

// A joint's movement over one update: translation and rotation deltas (in the joint's parent space).
struct JointDelta {
    math::Vec3 translation;
    math::Quat rotation;
};

class ProgramState {
private:
    const Program* program_;
    std::vector<float> params_;
    detail::ClipClocks clocks_;
    std::vector<float> blend_weights_; // every blend space's sample weights, refreshed while the program runs
    // The program's stack, one per kind of result (evaluate, joint_delta, clip_weights): sized once, reused.
    std::vector<Pose> pose_stack_;
    std::vector<JointDelta> delta_stack_;
    std::vector<detail::SlotRange> slot_stack_;

public:
    // Clip times at their start, parameters at their initial values. Allocates the pose stack once.
    explicit ProgramState(const Program& program);

    [[nodiscard]] const Program& program() const noexcept { return *program_; }

    void set(Param param, float value) noexcept;
    // False (and nothing changes) when the program has no parameter `name`.
    bool set(std::string_view name, float value) noexcept;
    [[nodiscard]] float get(Param param) const noexcept;

    // Seconds into clip `slot` (already wrapped).
    [[nodiscard]] float clip_time(std::size_t slot) const noexcept { return clocks_.time(slot); }
    // Seconds clip `slot` moved during the last update(): signed (backwards playback), loops unwrapped (a 0.4 s clip
    // advanced by 1 s reports 1).
    [[nodiscard]] float clip_advance(std::size_t slot) const noexcept { return clocks_.advance(slot); }
    void set_clip_time(std::size_t slot, float seconds) noexcept { clocks_.set_time(slot, seconds); }

    // Advances every clip by `seconds` times its speed, wrapped by its clip options. Clips of synced blend spaces
    // follow their space's cycle position, which advances at the weight-blended rate of its clips.
    void update(float seconds) noexcept;

    // A synced blend space's position in its cycle, [0, 1). Setting it moves its clips there at once.
    [[nodiscard]] float sync_phase(std::size_t space) const noexcept { return clocks_.cycle(space); }
    void set_sync_phase(std::size_t space, float cycle) noexcept { clocks_.set_cycle(space, cycle); }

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
};

} // namespace bytee::anim
