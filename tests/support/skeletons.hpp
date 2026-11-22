#pragma once

// Test skeletons.

#include <bytee/anim/skeleton.hpp>

#include <doctest/doctest.h>

#include <string>
#include <utility>

namespace bytee::tests {

// A small humanoid: hips -> spine -> head, hips -> left / right leg -> knee -> foot, spine -> left / right arm.
// Children are added before their parents on purpose (build() must sort).
inline anim::Skeleton humanoid() {
    anim::SkeletonBuilder builder;
    builder.add({.name = "left_foot", .parent = "left_knee", .rest = {.translation = {0, -0.45f, 0}}})
        .add({.name = "left_knee", .parent = "left_leg", .rest = {.translation = {0, -0.45f, 0}}})
        .add({.name = "hips", .rest = {.translation = {0, 1, 0}}})
        .add({.name = "spine", .parent = "hips", .rest = {.translation = {0, 0.25f, 0}}})
        .add({.name = "head", .parent = "spine", .rest = {.translation = {0, 0.4f, 0}}})
        .add({.name = "left_leg", .parent = "hips", .rest = {.translation = {0.1f, 0, 0}}})
        .add({.name = "right_leg", .parent = "hips", .rest = {.translation = {-0.1f, 0, 0}}})
        .add({.name = "right_knee", .parent = "right_leg", .rest = {.translation = {0, -0.45f, 0}}})
        .add({.name = "right_foot", .parent = "right_knee", .rest = {.translation = {0, -0.45f, 0}}})
        .add({.name = "left_arm",
              .parent = "spine",
              .rest = {.translation = {0.2f, 0.3f, 0},
                       .rotation = math::from_axis_angle(math::axis::z, -math::k_half_pi)}})
        .add({.name = "right_arm",
              .parent = "spine",
              .rest = {.translation = {-0.2f, 0.3f, 0},
                       .rotation = math::from_axis_angle(math::axis::z, math::k_half_pi)}});
    anim::Result<anim::Skeleton> skeleton = builder.build();
    REQUIRE(skeleton.has_value());
    return *std::move(skeleton);
}

// A single chain root -> joint_1 -> ... of `count` joints, each offset by `step` from its parent.
inline anim::Skeleton chain(std::size_t count, const math::Transform& step) {
    anim::SkeletonBuilder builder;
    for (std::size_t i = 0; i < count; ++i) {
        builder.add({.name = "joint_" + std::to_string(i),
                     .parent = i == 0 ? std::string{} : "joint_" + std::to_string(i - 1),
                     .rest = step});
    }
    anim::Result<anim::Skeleton> skeleton = builder.build();
    REQUIRE(skeleton.has_value());
    return *std::move(skeleton);
}

} // namespace bytee::tests
