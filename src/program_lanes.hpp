#pragma once

// The three meanings ProgramState gives a program (see program_interpreter.hpp): poses, one joint's movement, and
// how much each clip slot contributes.

#include "program_data.hpp"
#include "program_interpreter.hpp"

#include <bytee/anim/detail/slot_range.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstdint>
#include <span>

namespace bytee::anim::detail {

// Poses: what evaluate() shows.
class PoseLane {
public:
    using Value = Pose;

private:
    const ProgramData& program_;
    std::span<const float> times_; // per clip slot

public:
    PoseLane(const ProgramData& program, std::span<const float> times) noexcept
        : program_(program)
        , times_(times) {}

    void rest(Pose& entry) const noexcept { entry.reset_to_rest(*program_.skeleton); }
    void clip(std::uint32_t slot, Pose& entry) const noexcept {
        const ClipSlot& clip = program_.clip_slots[slot];
        clip.clip->sample(times_[slot], entry, clip.options.wrap);
    }
    void blend(Pose& a, const Pose& b, float weight, MaskView mask) const noexcept {
        blend_poses(a, b, weight, mask.weights, a);
    }
    void additive(Pose& base, const Pose& layer, const Pose& reference, float weight, MaskView mask) const noexcept {
        add_pose_delta(base, layer, reference, weight, mask.weights, base);
    }
    void skip(Pose& /*entry*/, SlotRange /*clips*/) const noexcept {} // left unwritten: its weight is zero
    void blend_space(std::span<Pose> samples, std::span<const float> weights) const noexcept {
        accumulate_samples(samples, weights, [](const Pose& from, const Pose& to, float t, Pose& out) {
            blend_poses(from, to, t, {}, out);
        });
    }
};

// One joint's movement during the last update: what root motion reads (ProgramState::joint_delta).
class DeltaLane {
public:
    using Value = JointDelta;

private:
    const ProgramData& program_;
    JointIndex joint_;
    std::span<const float> times_;    // per clip slot
    std::span<const float> advances_; // per clip slot

public:
    DeltaLane(const ProgramData& program, JointIndex joint, std::span<const float> times,
              std::span<const float> advances) noexcept
        : program_(program)
        , joint_(joint)
        , times_(times)
        , advances_(advances) {}

    void rest(JointDelta& entry) const noexcept { entry = {}; }
    void clip(std::uint32_t slot, JointDelta& entry) const noexcept;
    void blend(JointDelta& a, const JointDelta& b, float weight, MaskView mask) const noexcept {
        a = lerp(a, b, masked(weight, mask));
    }
    void additive(JointDelta& base, const JointDelta& layer, const JointDelta& reference, float weight,
                  MaskView mask) const noexcept;
    void skip(JointDelta& entry, SlotRange /*clips*/) const noexcept { entry = {}; }
    void blend_space(std::span<JointDelta> samples, std::span<const float> weights) const noexcept {
        accumulate_samples(
            samples, weights,
            [](const JointDelta& from, const JointDelta& to, float t, JointDelta& out) { out = lerp(from, to, t); });
    }

private:
    [[nodiscard]] static JointDelta lerp(const JointDelta& a, const JointDelta& b, float t) noexcept {
        return {math::lerp(a.translation, b.translation, t), math::nlerp(a.rotation, b.rotation, t)};
    }
    [[nodiscard]] float masked(float weight, MaskView mask) const noexcept {
        return mask.weights.empty() ? weight : weight * mask.weights[joint_];
    }
};

// Clip slot ranges: how much each clip contributes (ProgramState::clip_weights). An entry is the range of clip slots
// its motion covers; combining entries scales the weights of their slots.
class SlotWeightLane {
public:
    using Value = SlotRange;

private:
    std::span<float> weights_;    // per clip slot
    std::uint32_t next_slot_ = 0; // the first slot after the code run so far

public:
    // `weights` start at zero.
    explicit SlotWeightLane(std::span<float> weights) noexcept
        : weights_(weights) {}

    void rest(SlotRange& entry) const noexcept { entry = {next_slot_, next_slot_}; }
    void clip(std::uint32_t slot, SlotRange& entry) noexcept {
        weights_[slot] = 1.0f;
        entry = {slot, slot + 1};
        next_slot_ = slot + 1;
    }
    // Plain blends split between their inputs; masked blends are layers: the base keeps its weight.
    void blend(SlotRange& a, const SlotRange& b, float weight, MaskView mask) const noexcept {
        if (mask.weights.empty()) {
            scale(a, 1.0f - weight);
            scale(b, weight);
        } else {
            scale(b, weight * mask.largest);
        }
        a.end = b.end;
    }
    void additive(SlotRange& base, const SlotRange& layer, const SlotRange& reference, float weight,
                  MaskView mask) const noexcept {
        scale(reference, 0.0f);
        scale(layer, mask.weights.empty() ? weight : weight * mask.largest);
        base.end = reference.end;
    }
    void skip(SlotRange& entry, SlotRange clips) noexcept { // the skipped clips keep weight 0
        entry = clips;
        next_slot_ = clips.end;
    }
    void blend_space(std::span<SlotRange> samples, std::span<const float> weights) const noexcept {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            scale(samples[i], weights[i]);
        }
        samples[0].end = samples.back().end;
    }

private:
    void scale(SlotRange range, float factor) const noexcept {
        for (std::uint32_t slot = range.first; slot < range.end; ++slot) {
            weights_[slot] *= factor;
        }
    }
};

} // namespace bytee::anim::detail
