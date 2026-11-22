// inertializer.hpp: instant switches whose difference fades out smoothly.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/inertializer.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

// A pose of the chain skeleton with joint 0 at `position`, rotated by `angle` about Y, with stiffness `stiffness`.
anim::Pose pose_at(const anim::Skeleton& skeleton, Vec3 position, float angle = 0.0f, float stiffness = 1.0f) {
    anim::Pose pose{skeleton};
    pose.translations()[0] = position;
    pose.rotations()[0] = math::from_axis_angle(math::axis::y, angle);
    pose.stiffness()[0] = stiffness;
    return pose;
}

} // namespace

TEST_CASE("Without a transition the inertializer changes nothing") {
    const anim::Skeleton skeleton = bytee::tests::chain(3, {.translation = {0, 1, 0}});
    anim::Inertializer inertia{skeleton};
    for (int frame = 0; frame < 5; ++frame) {
        anim::Pose pose = pose_at(skeleton, Vec3{static_cast<float>(frame), 0, 0}, 0.1f * static_cast<float>(frame));
        const anim::Pose expected = pose;
        inertia.update(pose, 1.0f / 60.0f);
        CHECK(math::approx_equal(pose.local(0), expected.local(0)));
    }
    CHECK_FALSE(inertia.is_active());

    // A transition on the very first frame has no previous output to fade from.
    anim::Inertializer fresh{skeleton};
    anim::Pose pose = pose_at(skeleton, Vec3{5, 0, 0});
    fresh.transition(pose);
    fresh.update(pose, 1.0f / 60.0f);
    CHECK(pose.translations()[0] == Vec3{5, 0, 0});
    CHECK_FALSE(fresh.is_active());
}

TEST_CASE("A switch continues the old motion, then settles on the new one") {
    const anim::Skeleton skeleton = bytee::tests::chain(3, {.translation = {0, 1, 0}});
    anim::Inertializer inertia{skeleton};
    constexpr float dt = 1.0f / 60.0f;
    // The old motion moves along +X at 3 m/s.
    float x = 0.0f;
    for (int frame = 0; frame < 10; ++frame) {
        anim::Pose pose = pose_at(skeleton, Vec3{x, 0, 0});
        inertia.update(pose, dt);
        x += 3.0f * dt;
    }
    const float last_x = x - 3.0f * dt;

    // Switch to a motion standing still at x = 10: this frame shows where the old motion was heading.
    anim::Pose pose = pose_at(skeleton, Vec3{10, 0, 0});
    inertia.transition(pose, 0.1f);
    inertia.update(pose, dt);
    CHECK(pose.translations()[0].x == doctest::Approx(last_x + 3.0f * dt));
    CHECK(inertia.is_active());

    // It keeps moving a little the old way (momentum), then converges on 10 without overshooting much.
    float previous = pose.translations()[0].x;
    pose = pose_at(skeleton, Vec3{10, 0, 0});
    inertia.update(pose, dt);
    CHECK(pose.translations()[0].x > previous);
    float largest_overshoot = 0.0f;
    for (int frame = 0; frame < 120; ++frame) {
        pose = pose_at(skeleton, Vec3{10, 0, 0});
        inertia.update(pose, dt);
        largest_overshoot = std::max(largest_overshoot, pose.translations()[0].x - 10.0f);
        previous = pose.translations()[0].x;
    }
    CHECK(largest_overshoot <= 0.0f); // the offset starts below the target and approaches from that side
    CHECK(previous == doctest::Approx(10.0f).epsilon(1e-4));
    CHECK_FALSE(inertia.is_active());
}

TEST_CASE("Offsets follow the critically damped curve, independent of the frame rate") {
    const anim::Skeleton skeleton = bytee::tests::chain(2, {});
    const float halflife = 0.2f;
    const auto offset_after = [&](float total, int steps) {
        anim::Inertializer inertia{skeleton};
        anim::Pose pose = pose_at(skeleton, Vec3{0, 0, 0});
        inertia.update(pose, 0.01f); // one resting output: no velocity
        pose = pose_at(skeleton, Vec3{1, 0, 0});
        inertia.transition(pose, halflife);
        inertia.update(pose, 0.01f); // offset -1 applied, not decayed yet
        for (int i = 0; i < steps; ++i) {
            pose = pose_at(skeleton, Vec3{1, 0, 0});
            inertia.update(pose, total / static_cast<float>(steps));
        }
        return 1.0f - pose.translations()[0].x; // remaining offset
    };
    // x(t) = x0 (1 + y t) e^(-y t) with y = 2 ln 2 / halflife.
    const float y = 2.0f * std::numbers::ln2_v<float> / halflife;
    const float expected = (1.0f + y * halflife) * std::exp(-y * halflife);
    CHECK(offset_after(halflife, 1) == doctest::Approx(expected));
    CHECK(offset_after(halflife, 7) == doctest::Approx(expected));
    CHECK(offset_after(halflife, 60) == doctest::Approx(expected));
}

TEST_CASE("Rotations and stiffness are inertialized too; switching mid-transition stays continuous") {
    const anim::Skeleton skeleton = bytee::tests::chain(2, {});
    anim::Inertializer inertia{skeleton};
    constexpr float dt = 1.0f / 60.0f;
    anim::Pose pose = pose_at(skeleton, Vec3{}, 0.0f, 1.0f);
    inertia.update(pose, dt);
    pose = pose_at(skeleton, Vec3{}, 0.0f, 1.0f);
    inertia.update(pose, dt);

    pose = pose_at(skeleton, Vec3{}, 1.5f, 0.0f);
    inertia.transition(pose);
    inertia.update(pose, dt);
    CHECK(math::approx_same_rotation(pose.rotations()[0], Quat{}, 1e-5f)); // still the old rotation
    CHECK(pose.stiffness()[0] == doctest::Approx(1.0f));

    anim::Pose before_midway = pose;
    for (int frame = 0; frame < 6; ++frame) {
        before_midway = pose;
        pose = pose_at(skeleton, Vec3{}, 1.5f, 0.0f);
        inertia.update(pose, dt);
    }
    const Quat midway = pose.rotations()[0];
    const float midway_stiffness = pose.stiffness()[0];
    CHECK(math::angle_between(midway, Quat{}) > 0.05f);
    CHECK(math::angle_between(midway, math::from_axis_angle(math::axis::y, 1.5f)) > 0.05f);
    CHECK(midway_stiffness > 0.0f);
    CHECK(midway_stiffness < 1.0f);

    // A new switch now continues from the current output (one more frame at its velocity): no jump.
    const Quat step = midway * math::conjugate(before_midway.rotations()[0]);
    const Quat expected_rotation = step * midway;
    const float expected_stiffness = midway_stiffness + (midway_stiffness - before_midway.stiffness()[0]);
    pose = pose_at(skeleton, Vec3{}, -1.0f, 1.0f);
    inertia.transition(pose);
    inertia.update(pose, dt);
    CHECK(math::angle_between(pose.rotations()[0], expected_rotation) < 1e-3f);
    CHECK(pose.stiffness()[0] == doctest::Approx(expected_stiffness).epsilon(1e-3));

    for (int frame = 0; frame < 200; ++frame) {
        pose = pose_at(skeleton, Vec3{}, -1.0f, 1.0f);
        inertia.update(pose, dt);
    }
    CHECK(math::approx_same_rotation(pose.rotations()[0], math::from_axis_angle(math::axis::y, -1.0f), 1e-4f));
    CHECK(pose.stiffness()[0] == doctest::Approx(1.0f));

    inertia.reset();
    CHECK_FALSE(inertia.is_active());
}
