// skeleton.hpp: building, validation, parents-first order, name lookup and ancestry.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/skeleton.hpp>

#include <doctest/doctest.h>

#include <limits>
#include <span>
#include <string>

namespace anim = bytee::anim;
namespace math = bytee::math;

namespace {

anim::Error build_error(const anim::SkeletonBuilder& builder) {
    const anim::Result<anim::Skeleton> skeleton = builder.build();
    REQUIRE_FALSE(skeleton.has_value());
    CHECK(skeleton.error().code == anim::ErrorCode::InvalidData);
    return skeleton.error();
}

} // namespace

TEST_CASE("build() sorts joints parents first, depth-first in order of addition") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    REQUIRE(skeleton.joint_count() == 11);
    const char* expected[] = {"hips",      "spine",     "head",      "left_arm",   "right_arm", "left_leg",
                              "left_knee", "left_foot", "right_leg", "right_knee", "right_foot"};
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(skeleton.name(i) == expected[i]);
        const anim::JointIndex parent = skeleton.parent(i);
        CHECK((parent == anim::k_no_parent || parent < i));
    }
    CHECK(skeleton.parent(0) == anim::k_no_parent);
    CHECK(skeleton.name(skeleton.parent(*skeleton.find_joint("left_foot"))) == "left_knee");
    CHECK(skeleton.name(skeleton.parent(*skeleton.find_joint("right_arm"))) == "spine");
    // The rest pose follows the new order.
    CHECK(skeleton.rest_pose()[0].translation == math::Vec3{0, 1, 0});
    CHECK(skeleton.rest_pose()[*skeleton.find_joint("head")].translation == math::Vec3{0, 0.4f, 0});
}

TEST_CASE("Several roots keep their order") {
    anim::SkeletonBuilder builder;
    builder.add({.name = "prop_child", .parent = "prop"})
        .add({.name = "body"})
        .add({.name = "prop"})
        .add({.name = "body_child", .parent = "body"});
    const anim::Result<anim::Skeleton> skeleton = builder.build();
    REQUIRE(skeleton.has_value());
    CHECK(skeleton->name(0) == "body");
    CHECK(skeleton->name(1) == "body_child");
    CHECK(skeleton->name(2) == "prop");
    CHECK(skeleton->name(3) == "prop_child");
    CHECK(skeleton->parent(2) == anim::k_no_parent);
}

TEST_CASE("find_joint finds every joint by name and nothing else") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(skeleton.find_joint(skeleton.name(i)) == i);
    }
    CHECK_FALSE(skeleton.find_joint("tail").has_value());
    CHECK_FALSE(skeleton.find_joint("").has_value());
    CHECK_FALSE(skeleton.find_joint("hip").has_value());
    CHECK_FALSE(skeleton.find_joint("hipsx").has_value());
    CHECK_FALSE(anim::Skeleton{}.find_joint("hips").has_value());
}

TEST_CASE("is_ancestor follows the hierarchy") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const auto joint = [&](const char* name) { return *skeleton.find_joint(name); };
    CHECK(skeleton.is_ancestor(joint("hips"), joint("left_foot")));
    CHECK(skeleton.is_ancestor(joint("left_leg"), joint("left_foot")));
    CHECK(skeleton.is_ancestor(joint("spine"), joint("spine")));
    CHECK_FALSE(skeleton.is_ancestor(joint("left_leg"), joint("right_foot")));
    CHECK_FALSE(skeleton.is_ancestor(joint("left_foot"), joint("hips")));
    CHECK_FALSE(skeleton.is_ancestor(joint("spine"), joint("left_knee")));
}

TEST_CASE("build() rejects invalid hierarchies with a clear message") {
    CHECK(build_error(anim::SkeletonBuilder{}).message == "skeleton has no joints");
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.parent = "root"});
        CHECK(build_error(builder).message == "joint 1 has no name");
    }
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "arm", .parent = "root"}).add({.name = "arm", .parent = "root"});
        CHECK(build_error(builder).message == "duplicate joint name 'arm'");
    }
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "arm", .parent = "torso"});
        CHECK(build_error(builder).message == "joint 'arm' has unknown parent 'torso'");
    }
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "self", .parent = "self"});
        CHECK(build_error(builder).message == "joint 'self' is part of a parent cycle");
    }
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "a", .parent = "b"}).add({.name = "b", .parent = "a"});
        CHECK(build_error(builder).message == "joint 'a' is part of a parent cycle");
    }
}

TEST_CASE("build() rejects invalid rest transforms and normalizes rest rotations") {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::string expected = "joint 'arm' has an invalid rest transform (not finite, or a zero rotation)";
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "arm", .parent = "root", .rest = {.translation = {nan, 0, 0}}});
        CHECK(build_error(builder).message == expected);
    }
    {
        anim::SkeletonBuilder builder;
        builder.add({.name = "root"}).add({.name = "arm", .parent = "root", .rest = {.rotation = {0, 0, 0, 0}}});
        CHECK(build_error(builder).message == expected);
    }
    // A scaled quaternion is a valid rotation; the skeleton stores it normalized (so save() then load() round-trips).
    anim::SkeletonBuilder builder;
    builder.add({.name = "root", .rest = {.rotation = {0, 0, 0, 2}}});
    const anim::Result<anim::Skeleton> skeleton = builder.build();
    REQUIRE(skeleton.has_value());
    CHECK(skeleton->rest_pose()[0].rotation == math::Quat{});
    const anim::Result<anim::Skeleton> loaded = anim::load_skeleton(anim::save(*skeleton));
    REQUIRE(loaded.has_value());
    CHECK(loaded->fingerprint() == skeleton->fingerprint());
}

TEST_CASE("The joint limit is k_max_joints") {
    anim::SkeletonBuilder builder;
    for (std::size_t i = 0; i < anim::k_max_joints; ++i) {
        builder.add({.name = "j" + std::to_string(i), .parent = i == 0 ? "" : "j0"});
    }
    const anim::Result<anim::Skeleton> largest = builder.build();
    REQUIRE(largest.has_value());
    CHECK(largest->joint_count() == anim::k_max_joints);
    CHECK(largest->find_joint("j65534") == anim::JointIndex{65534});

    builder.add({.name = "one_too_many"});
    CHECK(build_error(builder).message == "skeleton has 65536 joints, more than the maximum of 65535");
}

TEST_CASE("Subtrees are contiguous: subtree_end and is_ancestor agree with walking up the parents") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    for (anim::JointIndex ancestor = 0; ancestor < skeleton.joint_count(); ++ancestor) {
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            bool below = false;
            for (anim::JointIndex up = joint; up != anim::k_no_parent; up = skeleton.parent(up)) {
                below = below || up == ancestor;
            }
            CHECK(skeleton.is_ancestor(ancestor, joint) == below);
            CHECK((joint >= ancestor && joint < skeleton.subtree_end(ancestor)) == below);
        }
    }
    CHECK(skeleton.subtree_end(0) == skeleton.joint_count()); // hips carry everything
    CHECK(skeleton.subtree_end(*skeleton.find_joint("head")) == *skeleton.find_joint("head") + 1u);
}

TEST_CASE("parents() lists parent(i) for every joint; the builder counts what was added") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::span<const anim::JointIndex> parents = skeleton.parents();
    REQUIRE(parents.size() == skeleton.joint_count());
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(parents[i] == skeleton.parent(i));
        CHECK(skeleton.is_root(i) == (parents[i] == anim::k_no_parent));
    }
    CHECK(anim::Skeleton{}.parents().empty());

    anim::SkeletonBuilder builder;
    CHECK(builder.size() == 0);
    builder.add({.name = "a"}).add({.name = "a"}); // counted as added; build() rejects the duplicate
    CHECK(builder.size() == 2);
    CHECK(build_error(builder).message == "duplicate joint name 'a'");
}
