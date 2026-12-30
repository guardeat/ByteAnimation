#pragma once

// The clip player's debug lines: bones colored by stiffness (orange holds the pose, blue is limp; a foot's bone is
// green while it is in contact), and the look-at target.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/render/frame.hpp>

#include <span>
#include <vector>

namespace bytee::samples {

struct SkeletonLinesDesc {
    const anim::Skeleton& skeleton;
    std::span<const math::Mat4> model; // model-space joints
    std::span<const float> stiffness;  // per joint
    const anim::Clip* contact_clip;    // whose contacts plant the feet (null: none)
    float contact_time;
    math::Mat4 placed; // model space -> the scene
};

// Appends a bone from each joint to its parent.
void add_skeleton_lines(const SkeletonLinesDesc& desc, std::vector<render::LineVertex>& lines);

// Appends a small cross (arms of length `arm` along the axes) at `center` in model space.
void add_target_lines(math::Vec3 center, float arm, const math::Mat4& placed, std::vector<render::LineVertex>& lines);

} // namespace bytee::samples
