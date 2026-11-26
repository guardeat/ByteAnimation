#pragma once

// The clip player's look-at goal: the head (or the neck) follows a target circling it at its height, turning from the
// model's estimated forward.

#include <bytee/anim/goals.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/vec.hpp>

#include <optional>
#include <span>

namespace bytee::samples {

class LookAt {
private:
    anim::GoalId goal_;
    anim::JointIndex joint_;
    math::Vec3 facing_;
    float radius_; // of the target's circle
    math::Vec3 target_;

public:
    // Adds the goal (disabled) to `goals`, turning `head` from `facing`; nothing if the goal cannot be made. `size`:
    // the model's height.
    [[nodiscard]] static std::optional<LookAt> create(const anim::Skeleton& skeleton, anim::Goals& goals,
                                                      anim::JointIndex head, math::Vec3 facing, float size);

    LookAt(anim::GoalId goal, anim::JointIndex joint, math::Vec3 facing, float radius) noexcept;

    // Enables or disables the goal and moves the target: `seconds` since the player started, `model` the last
    // model-space joint matrices (the target circles the head where it was).
    void update(anim::Goals& goals, bool enabled, float seconds, std::span<const math::Mat4> model);

    [[nodiscard]] anim::JointIndex joint() const noexcept { return joint_; }
    [[nodiscard]] math::Vec3 target() const noexcept { return target_; }
};

// The joint that looks: the head, or the neck for models without one.
[[nodiscard]] std::optional<anim::JointIndex> find_head(const anim::Skeleton& skeleton);

} // namespace bytee::samples
