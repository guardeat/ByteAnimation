// physics module, in a BytePhysics scripted world (no physics engine): PhysicalCharacter while animated — the body
// it builds, what it drives, hit stiffness dips and their recovery, the knock-down threshold, where impulses go, mass,
// sleep, creation errors and the body's lifetime.

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/scripted_character.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

namespace anim = bytee::anim;
namespace math = bytee::math;
namespace physics = bytee::physics;
using anim::JointIndex;
using bytee::tests::joint;
using bytee::tests::model_of;
using math::Vec3;
using Scene = bytee::tests::ScriptedScene;
using State = anim::ReactionState;

namespace {

constexpr float k_transform_tolerance = 1e-5f; // float rounding through a few transform products (meters, radians)
constexpr Vec3 k_light_push{0, 0, -1};         // N·s: ~0.014 m/s for the 70 kg humanoid, far below a knock-down

// Binary fractions (see k_scripted_frame): every stiffness below is exact. The hit joint keeps 1/4 of its stiffness (a
// dip of 3/4), halved per joint of distance, recovering 1/4 per frame (a full dip recovers over 0.5 s: 4 frames).
constexpr anim::ReactionOptions k_hit_options{.hit_stiffness = 0.25f, .hit_spread = 0.5f, .recovery_time = 0.5f};
constexpr float k_hit_dip = 0.75f;
constexpr float k_recovery_per_frame = 0.25f;
constexpr float k_animated_stiffness = 0.5f;

// The humanoid's joints and their distance (joints along the skeleton) from the spine.
struct JointDistance {
    std::string_view name;
    int distance = 0;
};
constexpr JointDistance k_from_spine[] = {
    {"spine", 0},     {"hips", 1},      {"head", 1},       {"left_arm", 1},  {"right_arm", 1},  {"left_leg", 2},
    {"right_leg", 2}, {"left_knee", 3}, {"right_knee", 3}, {"left_foot", 4}, {"right_foot", 4},
};

// The dip `frames` frames after a hit at the spine, at a joint `distance` away from it.
[[nodiscard]] float spine_hit_dip(int distance, int frames) {
    return std::max(k_hit_dip * std::ldexp(1.0f, -distance) - k_recovery_per_frame * static_cast<float>(frames), 0.0f);
}

} // namespace

TEST_CASE("Creation builds one part per joint at the placed pose, motors untouched until the first update") {
    const math::Transform placement{.translation = {1, 0, 2}, .rotation = math::from_axis_angle(math::axis::y, 0.5f)};
    Scene scene{{}, placement};
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(scene.skeleton);
    REQUIRE(scene.parts() == scene.skeleton.joint_count());
    const auto model = model_of(scene.skeleton, scene.animated);
    float mass = 0.0f;
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        CHECK(math::approx_equal(scene.built[i], placement * model[i], k_transform_tolerance));
        CHECK(scene.world.mass(scene.part_body(i)) == desc.parts[i].mass);
        CHECK(scene.character->part_joint(static_cast<std::uint32_t>(i)) == i);
        mass += desc.parts[i].mass;
    }
    CHECK(scene.drive_count() == 0);
    CHECK(scene.character->mass() == mass);
    CHECK(scene.character->state() == State::Animated);
}

TEST_CASE("Animated: every body is driven toward the placed animation with the animation's stiffness") {
    const math::Transform placement{.translation = {1, 0, 2}, .rotation = math::from_axis_angle(math::axis::y, 0.5f)};
    Scene scene{{}, placement};
    scene.animated.translations()[joint(scene.skeleton, "hips")] = {0.1f, 0.9f, 0.05f};
    scene.animated.rotations()[joint(scene.skeleton, "spine")] = math::from_axis_angle(math::axis::x, 0.3f);
    scene.animated.rotations()[joint(scene.skeleton, "left_knee")] = math::from_axis_angle(math::axis::x, -0.8f);
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        scene.animated.stiffness()[i] = 0.0625f * static_cast<float>(i + 1);
    }
    scene.run_frames(1);

    REQUIRE(scene.drive().size() == scene.skeleton.joint_count());
    CHECK(scene.drive_count() == 1);
    const auto model = model_of(scene.skeleton, scene.animated);
    // The root: its world transform. Every other body: its local rotation (each body's parent is its joint's parent).
    CHECK(math::approx_equal(scene.drive()[0].target, placement * model[0], k_transform_tolerance));
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        CHECK(scene.drive()[i].strength == scene.animated.stiffness()[i]);
        if (i != 0) {
            CHECK(math::approx_same_rotation(scene.drive()[i].target.rotation, scene.animated.rotations()[i],
                                             k_transform_tolerance));
        }
    }
}

TEST_CASE("Animated: bodies where the motors pull them read back as the animation") {
    Scene scene{{}, {.translation = {0, 0.5f, 0}}};
    scene.animated.rotations()[joint(scene.skeleton, "spine")] = math::from_axis_angle(math::axis::x, 0.3f);
    scene.animated.rotations()[joint(scene.skeleton, "right_knee")] = math::from_axis_angle(math::axis::x, -0.6f);
    scene.run_frames(1);
    scene.follow_drive();
    anim::Pose shown{scene.skeleton};
    scene.character->read_pose(shown);
    const auto expected = model_of(scene.skeleton, scene.animated);
    const auto actual = model_of(scene.skeleton, shown);
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        CHECK(math::approx_equal(actual[i], expected[i], k_transform_tolerance));
    }
}

TEST_CASE("A hit dips stiffness around the hit joint and the dip recovers linearly") {
    Scene scene{k_hit_options};
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    scene.character->hit(joint(scene.skeleton, "spine"), k_light_push);
    REQUIRE(scene.character->state() == State::Animated);
    CHECK(scene.character->hit_factor(joint(scene.skeleton, "spine")) == 1.0f - k_hit_dip);

    // Frame 0 is the frame of the hit (the full dip); the deepest dip (3/4) is gone after 3 frames of recovery.
    for (int frame = 0; frame < 5; ++frame) {
        scene.run_frames(1);
        for (const JointDistance& entry : k_from_spine) {
            CAPTURE(frame);
            CAPTURE(entry.name);
            const float dip = spine_hit_dip(entry.distance, frame);
            CHECK(scene.drive()[joint(scene.skeleton, entry.name)].strength == k_animated_stiffness * (1.0f - dip));
        }
    }
}

TEST_CASE("Overlapping hits keep the deeper dip at every joint") {
    Scene scene{k_hit_options};
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    const JointIndex spine = joint(scene.skeleton, "spine");
    const JointIndex head = joint(scene.skeleton, "head");
    scene.character->hit(spine, k_light_push);
    scene.run_frames(1); // spine dip 3/4 -> 1/2, head 3/8 -> 1/8
    scene.character->hit(head, k_light_push);
    scene.run_frames(1);
    CHECK(scene.drive()[head].strength == k_animated_stiffness * (1.0f - k_hit_dip)); // the new hit
    CHECK(scene.drive()[spine].strength == k_animated_stiffness * (1.0f - 0.5f));     // still the old one
    // The hips, two joints from the head: the new 3/16 is deeper than what is left of the old 3/8 (1/8).
    CHECK(scene.drive()[joint(scene.skeleton, "hips")].strength == k_animated_stiffness * (1.0f - 0.1875f));
}

TEST_CASE("Without recovery time a hit's dip lasts exactly the frame it lands") {
    Scene scene{{.hit_stiffness = 0.25f, .recovery_time = 0.0f}};
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    const JointIndex spine = joint(scene.skeleton, "spine");
    scene.character->hit(spine, k_light_push);
    scene.run_frames(1);
    CHECK(scene.drive()[spine].strength == k_animated_stiffness * 0.25f);
    CHECK(scene.character->hit_factor(spine) == 1.0f);
    scene.run_frames(1);
    CHECK(scene.drive()[spine].strength == k_animated_stiffness);
}

TEST_CASE("A hit changing the body's velocity by knock_down_speed knocks it down; just below staggers") {
    constexpr anim::ReactionOptions k_options{.knock_down_speed = 2.0f};
    Scene staggered{k_options};
    Scene knocked{k_options};
    const JointIndex head = joint(staggered.skeleton, "head");
    const float threshold = k_options.knock_down_speed * staggered.character->mass(); // N·s

    staggered.character->hit(head, {0, 0, -std::nextafter(threshold, 0.0f)});
    CHECK(staggered.character->state() == State::Animated);
    CHECK(staggered.character->hit_factor(head) < 1.0f);

    knocked.character->hit(head, {0, 0, -threshold});
    CHECK(knocked.character->state() == State::Falling);
    CHECK(knocked.character->hit_factor(head) == 1.0f); // falling, not staggering
    // The knock-down hit still pushes the head's part.
    const float head_mass = knocked.world.mass(knocked.part_body(head));
    CHECK(math::approx_equal(knocked.velocity(head), Vec3{0, 0, -threshold / head_mass}, 1e-5f));
}

TEST_CASE("A hit pushes the hit joint's body; a joint above the pelvis has none") {
    Scene scene;
    const JointIndex knee = joint(scene.skeleton, "left_knee");
    scene.character->hit(knee, {1, 2, 3});
    const float knee_mass = scene.world.mass(scene.part_body(knee));
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        CHECK(math::approx_equal(scene.velocity(i), i == knee ? Vec3{1, 2, 3} / knee_mass : Vec3{}, 1e-6f));
    }

    Scene rooted{{}, {}, bytee::tests::humanoid_with_arms({.root_node = true})};
    rooted.character->hit(joint(rooted.skeleton, "root"), k_light_push);
    for (std::uint32_t i = 0; i < rooted.parts(); ++i) {
        CHECK(rooted.velocity(i) == Vec3{});
    }
}

TEST_CASE("set_placement moves an animated character: the root is driven to the new place") {
    Scene scene;
    const math::Transform moved{.translation = {0.5f, 0, -1}, .rotation = math::from_axis_angle(math::axis::y, 1.0f)};
    scene.character->set_placement(moved);
    CHECK(scene.character->placement() == moved);
    scene.run_frames(1);
    const auto model = model_of(scene.skeleton, scene.animated);
    CHECK(math::approx_equal(scene.drive()[0].target, moved * model[0], k_transform_tolerance));
}

TEST_CASE("is_asleep forwards the world's answer") {
    Scene scene;
    CHECK_FALSE(scene.character->is_asleep());
    scene.set_asleep(true);
    CHECK(scene.character->is_asleep());
}

TEST_CASE("create() fails without making a ragdoll for bad input, and passes a full world's error through") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Pose pose{skeleton};
    physics::World world = *physics::World::create();

    anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    desc.parts[2].mass = 0.0f;
    const auto invalid = anim::PhysicalCharacter::create(world, skeleton, desc, pose, {});
    REQUIRE_FALSE(invalid.has_value());
    CHECK(invalid.error().code == anim::ErrorCode::InvalidArgument);

    const anim::Skeleton other = bytee::tests::chain(3, {.translation = {0, 1, 0}});
    const auto mismatched = anim::PhysicalCharacter::create(world, skeleton, anim::Pose{other}, {});
    REQUIRE_FALSE(mismatched.has_value());
    CHECK(mismatched.error().code == anim::ErrorCode::InvalidArgument);

    const auto no_pelvis = anim::PhysicalCharacter::create(world, other, anim::Pose{other}, {});
    REQUIRE_FALSE(no_pelvis.has_value());
    CHECK(no_pelvis.error().code == anim::ErrorCode::InvalidData);
    CHECK(world.articulation_count() == 0);

    physics::World full_world = *physics::World::create({.capacity = {.bodies = 3}});
    const auto full = anim::PhysicalCharacter::create(full_world, skeleton, pose, {});
    REQUIRE_FALSE(full.has_value());
    CHECK(full.error().code == anim::ErrorCode::CapacityExceeded);
}

TEST_CASE("A character destroys its body exactly once, however it was moved") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Pose pose{skeleton};
    physics::World world = *physics::World::create();
    {
        anim::Result<anim::PhysicalCharacter> first = anim::PhysicalCharacter::create(world, skeleton, pose, {});
        anim::Result<anim::PhysicalCharacter> second = anim::PhysicalCharacter::create(world, skeleton, pose, {});
        REQUIRE(first.has_value());
        REQUIRE(second.has_value());
        const physics::ArticulationId first_body = first->articulation();
        const physics::ArticulationId second_body = second->articulation();
        anim::PhysicalCharacter moved{*std::move(first)};
        std::optional<anim::PhysicalCharacter> held{std::move(moved)};
        CHECK(world.articulation_count() == 2);
        *held = *std::move(second); // replaces the first character: its body goes
        CHECK_FALSE(world.contains(first_body));
        CHECK(world.contains(second_body));
        CHECK(world.articulation_count() == 1);
    }
    CHECK(world.articulation_count() == 0); // a destroyed body twice would assert (a stale id)
}
