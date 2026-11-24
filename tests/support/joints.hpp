#pragma once

// Looking up joints and computing model space in tests.

#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::tests {

// The joint called `name`; the test fails (instead of reading an empty optional) when there is none.
inline anim::JointIndex joint(const anim::Skeleton& skeleton, std::string_view name) {
    const std::optional<anim::JointIndex> index = skeleton.find_joint(name);
    REQUIRE_MESSAGE(index.has_value(), "no joint named '" << std::string{name} << "'");
    return *index;
}

// Every joint of `pose` in model space.
inline std::vector<math::Transform> model_of(const anim::Skeleton& skeleton, const anim::Pose& pose) {
    std::vector<math::Transform> model(skeleton.joint_count());
    anim::to_model(skeleton, pose, model);
    return model;
}

// The largest angle (radians) between the two poses' local rotations of the same joint.
inline float max_rotation_error(const anim::Pose& a, const anim::Pose& b) {
    REQUIRE(a.joint_count() == b.joint_count());
    float worst = 0.0f;
    for (anim::JointIndex i = 0; i < a.joint_count(); ++i) {
        worst = std::max(worst, math::angle_between(a.rotations()[i], b.rotations()[i]));
    }
    return worst;
}

} // namespace bytee::tests
