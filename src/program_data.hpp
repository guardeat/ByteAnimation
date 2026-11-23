#pragma once

// What a compiled Program holds: instructions over a stack, clip slots, blend spaces, masks and parameters.
// Built by the compiler (compiler.hpp), immutable afterwards, read by ProgramState.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/detail/slot_range.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <variant>
#include <vector>

namespace bytee::anim::detail {

struct ParamInfo {
    std::string name;
    float initial = 0.0f;
};

struct MaskWeights {
    std::vector<float> weights; // one per joint, in [0, 1]
    float largest = 0.0f;       // clip_weights scales a masked layer by it
};

// Instructions run in order over a stack (post-order: inputs first); each pops its inputs and pushes its result.
struct RestOp {}; // push the rest pose
struct ClipOp {   // push clip slot `slot` at its time
    std::uint32_t slot = 0;
};
struct BlendOp { // pop b, a; push a blended toward b
    Weight weight;
    std::optional<Mask> mask;
};
struct AdditiveOp { // pop reference, layer, base; push base + (layer - reference)
    Weight weight;
    std::optional<Mask> mask;
};
struct BlendSpaceBeginOp { // compute the sample weights of blend space `space`
    std::uint32_t space = 0;
};
struct SkipIfZeroOp { // when `sample` of blend space `space` has no weight: push a placeholder, continue at `jump`
    std::uint32_t space = 0;
    std::uint32_t sample = 0;
    std::uint32_t jump = 0; // the instruction after the sample's code
    SlotRange clips;        // the clip slots of the skipped code
};
struct BlendSpaceOp { // pop the samples of blend space `space`; push their weighted blend
    std::uint32_t space = 0;
};
using Instruction = std::variant<RestOp, ClipOp, BlendOp, AdditiveOp, BlendSpaceBeginOp, SkipIfZeroOp, BlendSpaceOp>;

// One use of a clip inside the program (it has its own clock).
struct ClipSlot {
    const Clip* clip = nullptr;
    ClipOptions options;
    bool synced = false; // its time follows a synced blend space
};

// One use of a blend space (1D spaces use y = 0 and no y parameter).
struct BlendSpace {
    struct Sample {
        math::Vec2 position;
        std::optional<std::uint32_t> synced_slot; // synced spaces: the clip slot of a sample that is a clip
    };

    Param x;
    std::optional<Param> y;
    std::vector<Sample> samples;
    bool sync = false;
    std::uint32_t first_weight = 0; // where its sample weights start in a state's blend weights

    [[nodiscard]] std::span<float> weights_in(std::span<float> blend_weights) const noexcept {
        return blend_weights.subspan(first_weight, samples.size());
    }
    [[nodiscard]] std::span<const float> weights_in(std::span<const float> blend_weights) const noexcept {
        return blend_weights.subspan(first_weight, samples.size());
    }
};

struct ProgramData {
    const Skeleton* skeleton = nullptr;
    std::vector<Instruction> code;
    std::vector<ClipSlot> clip_slots;
    std::vector<BlendSpace> blend_spaces;
    std::vector<MaskWeights> masks;
    std::vector<ParamInfo> params;
    std::size_t blend_weight_count = 0; // sample weights of every blend space together
    std::size_t stack_depth = 0;
};

} // namespace bytee::anim::detail
