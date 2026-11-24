// inertializer.hpp, property tests: continuity at the switch, monotonic decay and reset on random poses.

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/random.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/inertializer.hpp>

#include <doctest/doctest.h>

#include <algorithm>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::Random;

namespace {

constexpr int k_iterations = 200;
// Rotation offsets go through a rotation vector and back (log / exp near a half turn loses a few bits).
constexpr float k_switch_tolerance = 1e-4f;
// angle_between uses acos, which turns float rounding of nearly equal rotations into ~5e-4 rad of noise.
constexpr float k_angle_noise = 1e-3f;
// Distances may stay equal for a frame once they are down to rounding; they never grow by more than that.
constexpr float k_distance_noise = 1e-6f;

// A random pose: translations within 1, any rotation, uniform scale in [0.5, 2), stiffness in [0.2, 0.8] (so the
// clamp to [0, 1] never hides the offset).
anim::Pose random_pose(const anim::Skeleton& skeleton, Random& random) {
    anim::Pose pose{skeleton};
    for (anim::JointIndex i = 0; i < pose.joint_count(); ++i) {
        const math::Transform transform = random.transform();
        pose.set_local(
            i, {.translation = transform.translation * 0.1f, .rotation = transform.rotation, .scale = transform.scale});
        pose.stiffness()[i] = random.uniform(0.2f, 0.8f);
    }
    return pose;
}

// The largest difference between the poses over every channel but rotation.
float max_linear_distance(const anim::Pose& a, const anim::Pose& b) {
    float worst = 0.0f;
    for (anim::JointIndex i = 0; i < a.joint_count(); ++i) {
        worst = std::max({worst, math::length(a.translations()[i] - b.translations()[i]),
                          math::length(a.scales()[i] - b.scales()[i]), math::abs(a.stiffness()[i] - b.stiffness()[i])});
    }
    return worst;
}

} // namespace

TEST_CASE("The first output after a switch is the previous output, then it settles on the new pose") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{201u};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Inertializer inertia{skeleton};
        const float dt = random.uniform(1.0f / 120.0f, 1.0f / 30.0f);
        // The old motion holds still: no velocity to extrapolate, the output must stay exactly where it was.
        const anim::Pose old_pose = random_pose(skeleton, random);
        for (int frame = 0; frame < 2; ++frame) {
            anim::Pose pose = old_pose;
            inertia.update(pose, dt);
        }
        const anim::Pose target = random_pose(skeleton, random);
        anim::Pose pose = target;
        inertia.transition(target, random.uniform(0.05f, 0.3f));
        inertia.update(pose, dt);
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            CHECK(math::approx_equal(pose.local(joint), old_pose.local(joint), k_switch_tolerance));
            CHECK(math::approx_equal(pose.stiffness()[joint], old_pose.stiffness()[joint], k_switch_tolerance));
        }
        CHECK(inertia.is_active());
    }
}

TEST_CASE("A moving output continues along its velocity through the switch") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{202u};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Inertializer inertia{skeleton};
        const float dt = random.uniform(1.0f / 120.0f, 1.0f / 30.0f);
        const anim::Pose first = random_pose(skeleton, random);
        anim::Pose second = first;
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            second.translations()[joint] += random.vec3(0.05f);
        }
        anim::Pose pose = first;
        inertia.update(pose, dt);
        pose = second;
        inertia.update(pose, dt);

        const anim::Pose target = random_pose(skeleton, random);
        pose = target;
        inertia.transition(target);
        inertia.update(pose, dt);
        // Extrapolated one frame ahead with the last frame's velocity.
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            const math::Vec3 expected = second.translations()[joint] * 2.0f - first.translations()[joint];
            CHECK(math::approx_equal(pose.translations()[joint], expected, k_switch_tolerance));
        }
    }
}

TEST_CASE("After a switch from rest the offset decays monotonically and reaches the target") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{203u};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Inertializer inertia{skeleton};
        const float dt = random.uniform(1.0f / 120.0f, 1.0f / 30.0f);
        const float halflife = random.uniform(0.05f, 0.3f);
        anim::Pose pose = random_pose(skeleton, random);
        inertia.update(pose, dt);

        const anim::Pose target = random_pose(skeleton, random);
        inertia.transition(target, halflife);
        float distance = max_linear_distance(pose, target) + k_distance_noise;
        float angle = bytee::tests::max_rotation_error(pose, target) + k_angle_noise;
        // 40 halflives: a jump of a few units fades far below the noticeable threshold.
        const int frames = static_cast<int>(40.0f * halflife / dt) + 1;
        for (int frame = 0; frame < frames; ++frame) {
            pose = target;
            inertia.update(pose, dt);
            const float now_distance = max_linear_distance(pose, target);
            const float now_angle = bytee::tests::max_rotation_error(pose, target);
            CHECK(now_distance <= distance + k_distance_noise);
            CHECK(now_angle <= angle + k_angle_noise);
            distance = now_distance;
            angle = now_angle;
        }
        CHECK(distance <= k_switch_tolerance);
        CHECK(angle <= k_angle_noise);
        CHECK_FALSE(inertia.is_active());
    }
}

TEST_CASE("After reset the inertializer passes poses through unchanged") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{204u};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Inertializer inertia{skeleton};
        anim::Pose pose = random_pose(skeleton, random);
        inertia.update(pose, 1.0f / 60.0f);
        const anim::Pose target = random_pose(skeleton, random);
        inertia.transition(target);
        REQUIRE(inertia.is_active());

        inertia.reset();
        CHECK_FALSE(inertia.is_active());
        for (int frame = 0; frame < 3; ++frame) {
            const anim::Pose expected = random_pose(skeleton, random);
            pose = expected;
            inertia.update(pose, 1.0f / 60.0f);
            for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
                CHECK(math::approx_equal(pose.local(joint), expected.local(joint)));
                CHECK(pose.stiffness()[joint] == expected.stiffness()[joint]);
            }
        }
    }
}
