#pragma once

// Test skeletons.

#include <bytee/anim/skeleton.hpp>

#include <doctest/doctest.h>

#include <initializer_list>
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

// How humanoid_with_arms() is built.
struct HumanoidShape {
    float scale = 1.0f;        // every length is multiplied by this (100: a rig in centimeters)
    bool root_node = false;    // a "root" joint at the origin above the hips (above the pelvis: no body)
    bool spine_helper = false; // spine -> spine_helper -> spine_helper_tip, a 2 cm bone (shorter than any body)
    float elbow_bend = 0.0f;   // radians: the forearms turn up (in the arms' vertical plane) at rest
};

// A humanoid with three-part arms and legs in a T-pose, facing +Z: hips -> spine -> head; spine -> left / right
// upper_arm -> forearm -> hand (along +X / -X); hips -> left / right leg -> knee -> foot (along -Y).
inline anim::Skeleton humanoid_with_arms(const HumanoidShape& shape = {}) {
    const auto at = [&shape](float x, float y, float z) { return math::Vec3{x, y, z} * shape.scale; };
    anim::SkeletonBuilder builder;
    if (shape.root_node) {
        builder.add({.name = "root"});
    }
    builder.add({.name = "hips", .parent = shape.root_node ? "root" : "", .rest = {.translation = at(0, 1, 0)}})
        .add({.name = "spine", .parent = "hips", .rest = {.translation = at(0, 0.25f, 0)}})
        .add({.name = "head", .parent = "spine", .rest = {.translation = at(0, 0.4f, 0)}});
    for (const float side : {1.0f, -1.0f}) {
        const std::string prefix = side > 0.0f ? "left_" : "right_";
        builder
            .add({.name = prefix + "upper_arm", .parent = "spine", .rest = {.translation = at(0.2f * side, 0.3f, 0)}})
            .add({.name = prefix + "forearm",
                  .parent = prefix + "upper_arm",
                  .rest = {.translation = at(0.3f * side, 0, 0),
                           .rotation = math::from_axis_angle(math::axis::z, shape.elbow_bend * side)}})
            .add({.name = prefix + "hand",
                  .parent = prefix + "forearm",
                  .rest = {.translation = at(0.25f * side, 0, 0)}})
            .add({.name = prefix + "leg", .parent = "hips", .rest = {.translation = at(0.1f * side, 0, 0)}})
            .add({.name = prefix + "knee", .parent = prefix + "leg", .rest = {.translation = at(0, -0.45f, 0)}})
            .add({.name = prefix + "foot", .parent = prefix + "knee", .rest = {.translation = at(0, -0.45f, 0)}});
    }
    if (shape.spine_helper) {
        builder.add({.name = "spine_helper", .parent = "spine", .rest = {.translation = at(0, 0.1f, 0.05f)}})
            .add({.name = "spine_helper_tip", .parent = "spine_helper", .rest = {.translation = at(0, 0, 0.02f)}});
    }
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
