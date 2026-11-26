#include "look_at.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/samples/model_info.hpp>

#include <cmath>
#include <utility>

namespace bytee::samples {

std::optional<LookAt> LookAt::create(const anim::Skeleton& skeleton, anim::Goals& goals, anim::JointIndex head,
                                     math::Vec3 facing, float size) {
    anim::Result<anim::LookAtGoal> goal = anim::look_at_goal(skeleton, skeleton.name(head), facing);
    if (!goal) {
        return std::nullopt;
    }
    goal->target.max_angle = math::radians(75.0f);
    const anim::GoalId id = goals.add(*std::move(goal));
    goals.set_enabled(id, false);
    return LookAt{id, head, facing, 0.6f * size};
}

LookAt::LookAt(anim::GoalId goal, anim::JointIndex joint, math::Vec3 facing, float radius) noexcept
    : goal_(goal)
    , joint_(joint)
    , facing_(facing)
    , radius_(radius) {}

// The target starts 60 degrees to the side, so the turn shows at once.
void LookAt::update(anim::Goals& goals, bool enabled, float seconds, std::span<const math::Mat4> model) {
    goals.set_enabled(goal_, enabled);
    const float angle = math::radians(60.0f) + 0.9f * seconds;
    const math::Vec3 side = math::cross(math::axis::y, facing_);
    const math::Vec3 head = model[joint_].columns[3].xyz();
    target_ = head + (facing_ * std::cos(angle) + side * std::sin(angle)) * radius_;
    goals.look_at(goal_).target = target_;
}

std::optional<anim::JointIndex> find_head(const anim::Skeleton& skeleton) {
    const std::optional<anim::JointIndex> head = joint_containing(skeleton, "head");
    return head ? head : joint_containing(skeleton, "neck");
}

} // namespace bytee::samples
