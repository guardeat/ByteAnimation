// physics module: how a skeleton's shape becomes a ragdoll (joints without a part, elbow and knee hinges and the
// forward direction, centimeter rigs, capsule sizes).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/physics_world.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;
using bytee::tests::joint_in_world;
using bytee::tests::k_frame;
using bytee::tests::step_for;
using math::Vec3;

namespace {

constexpr float k_axis_tolerance = 1e-5f; // hinge axes are cross products of exact unit bones: float noise only

// The part of `desc` at `joint`; the test fails when there is none.
const anim::RagdollPart& part_at(const anim::RagdollDesc& desc, anim::JointIndex joint) {
    for (const anim::RagdollPart& part : desc.parts) {
        if (part.joint == joint) {
            return part;
        }
    }
    FAIL("no part at joint " << joint);
    return desc.parts.front();
}

// The hinge at the joint called `name`; the test fails when that part is a swing-twist joint.
anim::HingeLimits hinge_at(const anim::Skeleton& skeleton, const anim::RagdollDesc& desc, std::string_view name) {
    const anim::RagdollPart& part = part_at(desc, joint(skeleton, name));
    REQUIRE_MESSAGE(std::holds_alternative<anim::HingeLimits>(part.limits), std::string{name} << " is not a hinge");
    return std::get<anim::HingeLimits>(part.limits);
}

} // namespace

TEST_CASE("Joints without a part follow their nearest part and keep their animated local transforms") {
    const anim::Skeleton skeleton = bytee::tests::humanoid_with_arms({.root_node = true, .spine_helper = true});
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    const anim::JointIndex root = joint(skeleton, "root");
    const anim::JointIndex spine = joint(skeleton, "spine");
    const anim::JointIndex helper = joint(skeleton, "spine_helper");
    const anim::JointIndex tip = joint(skeleton, "spine_helper_tip");

    anim::Pose animated{skeleton};
    animated.translations()[root] = {0.3f, 0, 0.2f};
    animated.rotations()[root] = math::from_axis_angle(math::axis::y, 0.4f);
    animated.rotations()[helper] = math::from_axis_angle(math::axis::x, 0.3f);
    anim::PhysicsWorld world;
    world.add_ground(0.0f);
    const math::Transform placement{.translation = {0, 0.5f, 0}};
    anim::Ragdoll ragdoll = *world.create_ragdoll(skeleton, desc, placement, animated);

    CHECK(desc.parts[0].joint == joint(skeleton, "hips"));    // the pelvis is the root part, not the root node
    CHECK_FALSE(ragdoll.part_of(root).has_value());           // above the pelvis: no part at all
    CHECK(ragdoll.part_of(helper) == ragdoll.part_of(spine)); // a 2 cm bone: it follows the spine's part
    // Pins current behaviour; R3 changes it: a leaf below a skipped short bone still gets an end capsule (half its
    // nearest part's bone, here the spine's), so a twist helper's tip becomes a body of its own.
    REQUIRE(ragdoll.part_of(tip).has_value());
    CHECK(ragdoll.part_joint(*ragdoll.part_of(tip)) == tip);
    CHECK(part_at(desc, tip).parent == ragdoll.part_of(spine));
    // Pins current behaviour; R3 changes it: the spine's bone runs to its "main child", the child with the largest
    // subtree, which is the left upper arm (3 joints) rather than the head (1).
    CHECK(math::approx_equal(part_at(desc, spine).to, Vec3{0.2f, 0.3f, 0}, k_axis_tolerance));

    step_for(world, 0.5f); // falling: every part moves
    anim::Pose read = animated;
    ragdoll.read_pose(read, placement);
    CHECK(read.local(root) == animated.local(root)); // joints without a part keep what the given pose holds
    CHECK(read.local(helper) == animated.local(helper));
    // The parts are read relative to the animated root node: the hips dropped with the body until its feet (0.35 m
    // above the ground at the start) reached the ground.
    CHECK(read.translations()[joint(skeleton, "hips")].y < 1.0f - 0.3f);
}

TEST_CASE("Straight arms get elbow hinges bending forward; straight legs get knees bending backward") {
    const anim::Skeleton skeleton = bytee::tests::humanoid_with_arms();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton); // forward +Z
    const anim::HingeLimits left_elbow = hinge_at(skeleton, desc, "left_forearm");
    const anim::HingeLimits right_elbow = hinge_at(skeleton, desc, "right_forearm");
    // The left forearm (along +X) bends its hand toward +Z: positive rotation about -Y; the right one mirrors it.
    CHECK(math::approx_equal(left_elbow.axis, Vec3{0, -1, 0}, k_axis_tolerance));
    CHECK(math::approx_equal(right_elbow.axis, Vec3{0, 1, 0}, k_axis_tolerance));
    CHECK(left_elbow.min == doctest::Approx(-math::radians(5.0f)));
    CHECK(left_elbow.max == doctest::Approx(math::radians(150.0f)));
    CHECK(math::approx_equal(hinge_at(skeleton, desc, "left_knee").axis, Vec3{1, 0, 0}, k_axis_tolerance));
    // Only the elbows and knees are hinges: shoulders, hips, hands, feet, spine and head are swing-twist joints.
    std::size_t hinges = 0;
    for (const anim::RagdollPart& part : desc.parts) {
        hinges += std::holds_alternative<anim::HingeLimits>(part.limits) ? 1 : 0;
    }
    CHECK(hinges == 4);

    // Facing -Z flips every bend; facing +X turns the knees to bend toward -X.
    const anim::RagdollDesc backward = *anim::make_ragdoll_desc(skeleton, {.forward = {0, 0, -1}});
    CHECK(math::approx_equal(hinge_at(skeleton, backward, "left_forearm").axis, Vec3{0, 1, 0}, k_axis_tolerance));
    CHECK(math::approx_equal(hinge_at(skeleton, backward, "right_forearm").axis, Vec3{0, -1, 0}, k_axis_tolerance));
    CHECK(math::approx_equal(hinge_at(skeleton, backward, "left_knee").axis, Vec3{-1, 0, 0}, k_axis_tolerance));
    const anim::RagdollDesc sideways = *anim::make_ragdoll_desc(skeleton, {.forward = {1, 0, 0}});
    CHECK(math::approx_equal(hinge_at(skeleton, sideways, "left_knee").axis, Vec3{0, 0, -1}, k_axis_tolerance));
    // An arm along forward has no bend plane from it: any axis perpendicular to the forearm.
    const Vec3 along_forward = hinge_at(skeleton, sideways, "left_forearm").axis;
    CHECK(math::dot(along_forward, Vec3{1, 0, 0}) == doctest::Approx(0.0f));
    CHECK(math::length(along_forward) == doctest::Approx(1.0f));
}

TEST_CASE("An elbow hinge bends the hand forward and stops straightening at its limit") {
    const anim::Skeleton skeleton = bytee::tests::humanoid_with_arms();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    const anim::JointIndex forearm = joint(skeleton, "left_forearm");
    const Vec3 axis = hinge_at(skeleton, desc, "left_forearm").axis;
    constexpr float k_bend = 1.0f;         // radians
    constexpr float k_limit_slack = 0.03f; // radians a limit gives under the motor's pull (soft constraint)
    const auto hand_after = [&](float bend) {
        anim::PhysicsWorld world{{.gravity = {}}}; // no weight: the motors alone set the pose
        anim::Ragdoll ragdoll = *world.create_ragdoll(skeleton, desc, {}, anim::Pose{skeleton});
        anim::Pose target{skeleton};
        target.rotations()[forearm] = math::from_axis_angle(axis, bend);
        for (int frame = 0; frame < bytee::tests::frames_in(1.0f); ++frame) {
            ragdoll.drive(target, {});
            world.step(k_frame);
        }
        anim::Pose pose = target;
        ragdoll.read_pose(pose, {});
        return pose.rotations()[forearm];
    };
    const math::Quat bent = hand_after(k_bend);
    CHECK(math::angle_between(bent, math::from_axis_angle(axis, k_bend)) < 0.05f);
    CHECK((bent * Vec3{1, 0, 0}).z > 0.5f); // the hand moved forward
    const math::AxisAngle straightened = math::to_axis_angle(hand_after(-k_bend));
    CHECK(straightened.angle < math::radians(5.0f) + k_limit_slack);
}

TEST_CASE("A limb bent at rest bends in its own plane, whatever the forward direction") {
    constexpr float k_rest_bend = 0.5f; // radians: the forearms turn up, in the vertical plane of the arms
    const anim::Skeleton skeleton = bytee::tests::humanoid_with_arms({.elbow_bend = k_rest_bend});
    for (const Vec3 forward : {Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
        CAPTURE(forward);
        const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton, {.forward = forward});
        const anim::HingeLimits left = hinge_at(skeleton, desc, "left_forearm");
        // cross(upper arm, forearm) = +Z for the left arm, -Z for the right; a rotation about Z keeps Z local.
        CHECK(math::approx_equal(left.axis, Vec3{0, 0, 1}, k_axis_tolerance));
        CHECK(math::approx_equal(hinge_at(skeleton, desc, "right_forearm").axis, Vec3{0, 0, -1}, k_axis_tolerance));
        // The range is measured from straight: the rest bend is already used up.
        CHECK(left.min == doctest::Approx(-(k_rest_bend + math::radians(5.0f))));
        CHECK(left.max == doctest::Approx(math::radians(150.0f) - k_rest_bend));
    }
}

TEST_CASE("A centimeter rig with meters_per_unit 0.01 behaves like the same rig in meters") {
    constexpr float k_mass = 60.0f;
    const anim::Skeleton meters = bytee::tests::humanoid_with_arms();
    const anim::Skeleton centimeters = bytee::tests::humanoid_with_arms({.scale = 100.0f});
    const anim::RagdollDesc desc_m = *anim::make_ragdoll_desc(meters, {.total_mass = k_mass});
    const anim::RagdollDesc desc_cm =
        *anim::make_ragdoll_desc(centimeters, {.meters_per_unit = 0.01f, .total_mass = k_mass});
    REQUIRE(desc_cm.parts.size() == desc_m.parts.size());
    CHECK(desc_cm.meters_per_unit == 0.01f);
    float mass = 0.0f;
    for (std::size_t i = 0; i < desc_cm.parts.size(); ++i) {
        CAPTURE(i);
        // The desc stays in model units (centimeters); the masses are the meter rig's.
        CHECK(desc_cm.parts[i].radius == doctest::Approx(100.0f * desc_m.parts[i].radius));
        CHECK(desc_cm.parts[i].mass == doctest::Approx(desc_m.parts[i].mass));
        mass += desc_cm.parts[i].mass;
    }
    CHECK(mass == doctest::Approx(k_mass));

    const math::Transform placement{.translation = {0, 0.5f, 0}};
    const auto hips_after = [&](const anim::Skeleton& skeleton, const anim::RagdollDesc& desc, float seconds) {
        anim::PhysicsWorld world;
        world.add_ground(0.0f);
        const anim::Ragdoll ragdoll = *world.create_ragdoll(skeleton, desc, placement, anim::Pose{skeleton});
        CHECK(ragdoll.mass() == doctest::Approx(k_mass));
        step_for(world, seconds);
        return joint_in_world(skeleton, ragdoll, placement, joint(skeleton, "hips"));
    };
    // In free fall (0.2 s: the feet have not reached the ground) both drop the same distance in world meters.
    constexpr float k_free_fall = 1e-3f; // meters: float rounding of the scaled shapes
    const Vec3 falling_m = hips_after(meters, desc_m, 0.2f);
    CHECK(falling_m.y < 1.5f - 0.15f); // g t^2 / 2 = 0.196 m
    CHECK(math::approx_equal(hips_after(centimeters, desc_cm, 0.2f), falling_m, k_free_fall));
    // At rest on the ground both lie at the same height.
    constexpr float k_rest = 0.02f; // meters: Jolt's penetration slop
    const Vec3 lying_m = hips_after(meters, desc_m, 4.0f);
    CHECK(lying_m.y < 0.5f);
    CHECK(hips_after(centimeters, desc_cm, 4.0f).y == doctest::Approx(lying_m.y).epsilon(k_rest / lying_m.y));
}

TEST_CASE("A part's capsule reaches past its bone by half a radius") {
    // One vertical part, hand made: its joint at the top, the bone running 1 m down.
    constexpr float k_length = 1.0f;
    constexpr float k_radius = 0.2f;
    constexpr float k_slop = 0.02f; // meters a resting body sinks into the ground (Jolt's penetration slop)
    const anim::Skeleton skeleton = bytee::tests::chain(1, {});
    const anim::RagdollDesc desc{.skeleton_fingerprint = skeleton.fingerprint(),
                                 .parts = {{.from = {}, .to = {0, -k_length, 0}, .radius = k_radius}}};
    anim::PhysicsWorld world;
    world.add_ground(0.0f);
    const math::Transform placement{.translation = {0, 2.0f, 0}};
    const anim::Ragdoll ragdoll = *world.create_ragdoll(skeleton, desc, placement, anim::Pose{skeleton});
    step_for(world, 2.0f); // it drops 0.8 m and stands on its lower cap, balanced exactly above it
    anim::Pose pose{skeleton};
    ragdoll.read_pose(pose, placement);
    CHECK(math::angle_between(pose.rotations()[0], math::Quat{}) < 0.01f); // still upright
    // Pins current behaviour; R3 changes it: the capsule is k_length + k_radius long overall (its half height is
    // (length - radius) / 2), centered on the bone, so its lower end is k_length + k_radius / 2 below the joint
    // instead of k_length (the bone's end).
    constexpr float k_expected = k_length + 0.5f * k_radius;
    CHECK(joint_in_world(skeleton, ragdoll, placement, 0).y ==
          doctest::Approx(k_expected).epsilon(k_slop / k_expected));
}
