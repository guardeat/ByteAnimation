#pragma once

// Private: what a ProgramState holds behind its pointer (sized once from its program, reused every frame).

#include "clip_clocks.hpp"
#include "slot_range.hpp"

#include <bytee/anim/pose.hpp>
#include <bytee/anim/program.hpp>

#include <vector>

namespace bytee::anim::detail {

struct ProgramStateData {
    std::vector<float> params;
    ClipClocks clocks;
    std::vector<float> blend_weights; // every blend space's sample weights, refreshed while the program runs
    // The program's stack, one per kind of result (evaluate, joint_delta, clip_weights): sized once, reused.
    std::vector<Pose> pose_stack;
    std::vector<JointDelta> delta_stack;
    std::vector<SlotRange> slot_stack;

    explicit ProgramStateData(const Program& program);
};

} // namespace bytee::anim::detail
