#pragma once

// The program interpreter: one loop over the instructions, given a meaning by a lane.
//
// A lane says what a stack entry holds and how each operation combines entries. ProgramState runs the same program
// with three lanes (program_lanes.hpp): poses (evaluate), one joint's movement (joint_delta) and clip slot ranges
// (clip_weights). A new kind of node is one instruction here and one function per lane.

#include "blend_space_weights.hpp"
#include "program_data.hpp"

#include <bytee/anim/detail/slot_range.hpp>
#include <bytee/math/scalar.hpp>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

namespace bytee::anim::detail {

// A blend's mask as the lanes see it: per-joint weights (empty: no mask) and the largest of them.
struct MaskView {
    std::span<const float> weights;
    float largest = 1.0f;
};

template <class Lane_>
concept ProgramLane = requires(Lane_& lane, typename Lane_::Value& entry, const typename Lane_::Value& input,
                               std::span<typename Lane_::Value> samples, std::span<const float> weights,
                               std::uint32_t slot, float weight, MaskView mask, SlotRange clips) {
    lane.rest(entry);                                 // entry = the rest pose
    lane.clip(slot, entry);                           // entry = clip slot `slot` at its time
    lane.blend(entry, input, weight, mask);           // entry = entry blended toward input
    lane.additive(entry, input, input, weight, mask); // entry = entry + (layer - reference)
    lane.skip(entry, clips);                          // entry stands for skipped code (zero weight)
    lane.blend_space(samples, weights);               // samples[0] = the weighted blend of the samples
};

// Accumulates the weighted samples into the first one: result = blend(result, sample, weight / weight so far), over
// the samples with weight (weights sum to 1, so at least one has weight). `blend(from, to, t, out)` may write `out`
// while reading `from`: the first two weighted samples blend straight into samples[0], no copy needed.
template <class Value_, class Blend_>
    requires std::invocable<Blend_&, const Value_&, const Value_&, float, Value_&>
void accumulate_samples(std::span<Value_> samples, std::span<const float> weights, Blend_&& blend) {
    float accumulated = 0.0f;
    std::optional<std::size_t> result; // where the blend so far is
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const float weight = weights[i];
        if (weight <= 0.0f) {
            continue;
        }
        accumulated += weight;
        if (result) {
            blend(samples[*result], samples[i], weight / accumulated, samples[0]);
        }
        result = result ? 0 : i;
    }
    if (result && *result != 0) { // a single sample with weight
        samples[0] = samples[*result];
    }
}

template <ProgramLane Lane_>
class Interpreter {
private:
    using Value = typename Lane_::Value;

    const ProgramData& program_;
    std::span<const float> params_;
    std::span<float> blend_weights_; // refreshed by BlendSpaceBeginOp
    Lane_& lane_;
    std::span<Value> stack_; // program.stack_depth entries
    std::size_t top_ = 0;    // entries in use
    std::size_t next_ = 0;   // the next instruction

public:
    Interpreter(const ProgramData& program, std::span<const float> params, std::span<float> blend_weights, Lane_& lane,
                std::span<Value> stack) noexcept
        : program_(program)
        , params_(params)
        , blend_weights_(blend_weights)
        , lane_(lane)
        , stack_(stack) {}

    // Runs the program; returns the number of entries left on the stack (1: the result is stack[0]).
    std::size_t run() noexcept {
        const std::span<const Instruction> code = program_.code;
        while (next_ < code.size()) {
            std::visit([this](const auto& op) { this->execute(op); }, code[next_++]);
        }
        return top_;
    }

private:
    void execute(const RestOp&) noexcept { lane_.rest(stack_[top_++]); }

    void execute(const ClipOp& op) noexcept { lane_.clip(op.slot, stack_[top_++]); }

    void execute(const BlendOp& op) noexcept {
        lane_.blend(stack_[top_ - 2], stack_[top_ - 1], weight_of(op.weight), mask_of(op.mask));
        top_ -= 1;
    }

    void execute(const AdditiveOp& op) noexcept {
        lane_.additive(stack_[top_ - 3], stack_[top_ - 2], stack_[top_ - 1], weight_of(op.weight), mask_of(op.mask));
        top_ -= 2;
    }

    void execute(const BlendSpaceBeginOp& op) noexcept {
        const BlendSpace& space = program_.blend_spaces[op.space];
        blend_space_weights(space, params_, space.weights_in(blend_weights_));
    }

    void execute(const SkipIfZeroOp& op) noexcept {
        if (program_.blend_spaces[op.space].weights_in(blend_weights_)[op.sample] <= 0.0f) {
            lane_.skip(stack_[top_++], op.clips); // reserves the sample's stack entry
            next_ = op.jump;
        }
    }

    void execute(const BlendSpaceOp& op) noexcept {
        const BlendSpace& space = program_.blend_spaces[op.space];
        const std::size_t count = space.samples.size();
        const std::size_t base = top_ - count;
        lane_.blend_space(stack_.subspan(base, count), space.weights_in(std::span<const float>{blend_weights_}));
        top_ = base + 1;
    }

    // Weights are clamped to [0, 1] when evaluated (parameters may hold any value).
    [[nodiscard]] float weight_of(const Weight& weight) const noexcept {
        const std::optional<Param> param = weight.param();
        return math::saturate(param ? params_[param->index()] : weight.constant());
    }

    [[nodiscard]] MaskView mask_of(const std::optional<Mask>& mask) const noexcept {
        if (!mask) {
            return {};
        }
        const MaskWeights& weights = program_.masks[mask->index()];
        return {.weights = weights.weights, .largest = weights.largest};
    }
};

} // namespace bytee::anim::detail
