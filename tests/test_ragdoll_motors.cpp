// physics module: joint limits (hinge knees) and stiffness motors (holding a pose, going limp, the root following its
// target).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <variant>

namespace anim = bytee::anim;
namespace math = bytee::math;
namespace physics = bytee::physics;
using bytee::tests::joint;
using math::Vec3;

namespace {

constexpr float k_frame = 1.0f / 60.0f;

// A humanoid ragdoll hanging in a world with gravity and no ground, driven toward `target` for `seconds`; returns the
// simulated pose.
anim::Pose simulate_driven(const anim::Skeleton& skeleton, const anim::Pose& target, float seconds,
                           const math::Transform& placement = {}) {
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = bytee::tests::make_world();
    anim::detail::Ragdoll ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, desc, placement, anim::Pose{skeleton});
    for (int frame = 0, frames = static_cast<int>(std::lround(seconds / k_frame)); frame < frames; ++frame) {
        ragdoll.drive(target, placement);
        world.step(k_frame);
    }
    anim::Pose pose = target;
    ragdoll.read_pose(pose, placement);
    return pose;
}

} // namespace

TEST_CASE("Knees become hinges bending backward; other joints are swing-twist joints") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    for (const anim::RagdollPart& part : desc.parts) {
        CAPTURE(skeleton.name(part.joint));
        const bool knee = part.joint == joint(skeleton, "left_knee") || part.joint == joint(skeleton, "right_knee");
        REQUIRE(std::holds_alternative<anim::HingeLimits>(part.limits) == knee);
        if (knee) {
            // A straight leg (along -Y) bends its foot backward (-Z): positive rotation about +X.
            const anim::HingeLimits& hinge = std::get<anim::HingeLimits>(part.limits);
            CHECK(math::approx_equal(hinge.axis, Vec3{1, 0, 0}, 1e-5f));
            CHECK(hinge.min == doctest::Approx(-math::radians(5.0f)));
            CHECK(hinge.max == doctest::Approx(math::radians(150.0f)));
        }
    }
    // Without hinges every joint is a swing-twist joint.
    const anim::RagdollDesc ball_joints = *anim::make_ragdoll_desc(skeleton, {.hinges = false});
    for (const anim::RagdollPart& part : ball_joints.parts) {
        CHECK(std::holds_alternative<anim::SwingTwistLimits>(part.limits));
    }
}

TEST_CASE("A hinge rotates about its axis only and stays within its limits") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex knee = joint(skeleton, "left_knee");
    const auto knee_after = [&](math::Quat target_rotation) {
        anim::Pose target{skeleton};
        target.rotations()[knee] = target_rotation;
        return simulate_driven(skeleton, target, 2.0f).rotations()[knee];
    };
    // Bending (about +X) is followed closely.
    const math::Quat bent = math::from_axis_angle(math::axis::x, 1.0f);
    CHECK(math::angle_between(knee_after(bent), bent) < 0.05f);
    // Bending sideways (about Z) is not possible: the knee stays straight.
    CHECK(math::angle_between(knee_after(math::from_axis_angle(math::axis::z, 0.8f)), math::Quat{}) < 0.05f);
    // Bending backward stops at the 5 degree limit.
    const math::AxisAngle overextended = math::to_axis_angle(knee_after(math::from_axis_angle(math::axis::x, -1.0f)));
    CHECK(overextended.angle < math::radians(5.0f) + 0.03f);
}

TEST_CASE("Stiffness sets motor strength: held joints stay, weaker ones sag, limp ones fall") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex arm = joint(skeleton, "left_arm");
    // The arm sticks out sideways in the rest pose: gravity turns it down unless its joint holds it.
    const auto sag_at = [&](float arm_stiffness) {
        anim::Pose target{skeleton}; // stiffness 1 everywhere else: the body holds its place
        target.stiffness()[arm] = arm_stiffness;
        return math::angle_between(simulate_driven(skeleton, target, 2.0f).rotations()[arm], target.rotations()[arm]);
    };
    const float held = sag_at(1.0f);
    const float soft = sag_at(0.5f);
    const float weak = sag_at(0.25f);
    const float limp = sag_at(0.0f);
    CHECK(held < 0.02f); // a 20 Hz spring
    CHECK(soft > held);
    CHECK(weak > soft);
    CHECK(limp == doctest::Approx(math::radians(45.0f)).epsilon(0.01)); // hanging at the swing limit
    CHECK(weak < limp);
}

TEST_CASE("A held root follows its target; a free one falls") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex hips = joint(skeleton, "hips");
    const math::Transform placement{.translation = {1, 2, 3}, .rotation = math::from_axis_angle(math::axis::y, 0.5f)};
    anim::Pose target{skeleton};
    target.translations()[hips] = {0.2f, 1.1f, -0.3f};

    // The root's motors hold the whole body up: it sags a few millimeters under the body's weight.
    const anim::Pose held = simulate_driven(skeleton, target, 2.0f, placement);
    CHECK(math::approx_equal(held.translations()[hips], target.translations()[hips], 0.015f));
    constexpr float k_settling_tilt = 0.05f; // radians: the body still sways a little from the 36 cm jump at the start
    CHECK(math::angle_between(held.rotations()[hips], math::Quat{}) < k_settling_tilt);

    target.stiffness()[hips] = 0.0f; // the rest of the body still holds its pose, but nothing holds it up
    const anim::Pose free = simulate_driven(skeleton, target, 1.0f, placement);
    CHECK(free.translations()[hips].y < 1.0f - 3.0f); // falling for a second: about 4.9 m
}

TEST_CASE("Ragdoll descs are validated: the problem and the part are named, creation refuses them") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc good = *anim::make_ragdoll_desc(skeleton);
    REQUIRE(anim::validate_ragdoll_desc(skeleton, good).has_value());
    const auto problem = [&](auto&& change) {
        anim::RagdollDesc desc = good;
        change(desc);
        const anim::Result<void> valid = anim::validate_ragdoll_desc(skeleton, desc);
        REQUIRE_FALSE(valid.has_value());
        CHECK(valid.error().code == anim::ErrorCode::InvalidArgument);
        physics::World world = bytee::tests::make_world();
        CHECK(anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton}).error().message ==
              valid.error().message);
        return valid.error().message;
    };
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts[1].limits = anim::HingeLimits{.min = 0.2f}; }) ==
          "ragdoll desc: part 1: hinge limits outside [-pi, 0] / [0, pi]");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.motors.frequency = -1.0f; }) ==
          "ragdoll desc: motor frequency and damping must be >= 0");
    CHECK(problem([](anim::RagdollDesc& desc) {
              desc.parts[2].joint = desc.parts[1].joint;
          }).ends_with("already has a part"));
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts[1].parent.reset(); }) ==
          "ragdoll desc: part 1: only the first part may be a root");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts[0].parent = 1; }) ==
          "ragdoll desc: part 0: the first part is the root: it has no parent");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts[1].mass = 0.0f; }) ==
          "ragdoll desc: part 1: its mass 0 is not positive");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts[1].radius = 0.0f; }) ==
          "ragdoll desc: part 1: its capsule is not finite or has no radius");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.meters_per_unit = 0.0f; }) ==
          "ragdoll desc: meters_per_unit 0 is not positive");
    CHECK(problem([](anim::RagdollDesc& desc) { desc.parts.clear(); }) == "ragdoll desc: no parts");
    // A parent part must be up the skeleton: the right knee hanging from the left leg's part (an earlier part).
    const anim::JointIndex knee = joint(skeleton, "right_knee");
    const anim::JointIndex left_leg = joint(skeleton, "left_leg");
    CHECK(problem([&](anim::RagdollDesc& desc) {
              for (anim::RagdollPart& part : desc.parts) {
                  if (part.joint == knee) {
                      for (std::size_t p = 0; p < desc.parts.size(); ++p) {
                          if (desc.parts[p].joint == left_leg) {
                              part.parent = p;
                          }
                      }
                  }
              }
          }).ends_with("its parent part's joint 'left_leg' is not an ancestor of 'right_knee'"));
}
