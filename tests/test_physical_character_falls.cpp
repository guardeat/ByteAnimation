// physics module, in a BytePhysics scripted world (no physics engine): PhysicalCharacter falling, settling, lying,
// facing and getting up — the motors in each state, the timers frame by frame, where it gets up and how it blends back.

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/scripted_character.hpp"

#include <bytee/anim/physical_character.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <initializer_list>
#include <optional>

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
constexpr float k_animated_stiffness = 0.5f;
constexpr float k_settle_time = 0.5f;  // 4 frames
constexpr Vec3 k_light_push{0, 0, -1}; // N·s: ~0.014 m/s for the 70 kg humanoid, far below a knock-down

// How the bodies come to rest, moved rigidly from where they were built: lying on the front (the root turned 90° about
// X turns forward, +Z, down) or on the back (about -X).
[[nodiscard]] math::Transform lying(float about_x) {
    return {.translation = {0.3f, -0.8f, 0.2f}, .rotation = math::from_axis_angle(math::axis::x, about_x)};
}
[[nodiscard]] math::Transform on_front() {
    return lying(math::k_half_pi);
}
[[nodiscard]] math::Transform on_back() {
    return lying(-math::k_half_pi);
}

} // namespace

TEST_CASE("Falling: the root is released and every joint keeps at most fall_stiffness") {
    Scene scene{{.fall_stiffness = 0.25f}};
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    const JointIndex head = joint(scene.skeleton, "head");
    scene.animated.stiffness()[head] = 0.125f; // already below the cap
    scene.character->fall();
    REQUIRE(scene.character->state() == State::Falling);
    scene.set_max_speed(5.0f); // still moving
    scene.run_frames(1);
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        const float expected = i == 0 ? 0.0f : i == head ? 0.125f : 0.25f;
        CHECK(scene.drive()[i].strength == expected);
    }
}

TEST_CASE("Falling: the output is the simulation") {
    const math::Transform placement{.translation = {1, 0, 2}};
    Scene scene{{}, placement};
    scene.character->fall();
    scene.set_max_speed(5.0f);
    scene.run_frames(1);
    scene.move_rigidly(on_front());
    anim::Pose shown{scene.skeleton};
    scene.character->read_pose(shown);
    const auto model = model_of(scene.skeleton, shown);
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        const math::Transform world = scene.transforms()[i];
        CHECK(math::approx_equal(placement * model[i], world, k_transform_tolerance));
    }
}

TEST_CASE("Settling: slower than settle_speed for settle_time lies down; a faster frame restarts the count") {
    Scene scene{{.settle_speed = 0.25f, .settle_time = k_settle_time}};
    scene.character->fall();
    scene.set_max_speed(0.125f);
    scene.run_frames(3);
    CHECK(scene.character->state() == State::Falling);
    scene.set_max_speed(0.25f); // not slower than settle_speed
    scene.run_frames(1);
    CHECK(scene.character->state() == State::Falling);
    scene.set_max_speed(0.125f);
    scene.run_frames(3);
    CHECK(scene.character->state() == State::Falling);
    scene.run_frames(1);
    CHECK(scene.character->state() == State::Lying);
}

TEST_CASE("Lying: every motor is off, and the character gets up after exactly get_up_delay") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = 1.0f}}; // 8 frames
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    scene.lie(on_back(), k_settle_time);
    for (int frame = 0; frame < 7; ++frame) {
        scene.run_frames(1);
        CAPTURE(frame);
        REQUIRE(scene.character->state() == State::Lying);
        CHECK(std::ranges::all_of(scene.drive(), [](const physics::PartDrive& body) { return body.strength == 0.0f; }));
    }
    scene.run_frames(1);
    CHECK(scene.character->state() == State::GettingUp);
}

TEST_CASE("Without get_up_delay the character lies until get_up(); get_up() works only while lying") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}};
    CHECK_FALSE(scene.character->get_up()); // animated
    scene.character->fall();
    CHECK_FALSE(scene.character->get_up()); // falling
    scene.lie(on_back(), k_settle_time);
    scene.run_frames(80); // 10 s
    CHECK(scene.character->state() == State::Lying);
    CHECK(scene.character->get_up());
    CHECK(scene.character->state() == State::GettingUp);
    CHECK_FALSE(scene.character->get_up()); // getting up
}

TEST_CASE("Facing comes from the lying root: forward pointing down is on the front") {
    Scene front{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}};
    Scene back{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}};
    front.lie(on_front(), k_settle_time);
    back.lie(on_back(), k_settle_time);
    CHECK(front.character->facing() == anim::Facing::Down);
    CHECK(back.character->facing() == anim::Facing::Up);
    REQUIRE(front.character->get_up());
    REQUIRE(back.character->get_up());
    CHECK(front.character->facing() == anim::Facing::Down);
    CHECK(back.character->facing() == anim::Facing::Up);
}

TEST_CASE("Getting up moves the placement under the root: its heading is the root's turn about Y, its height kept") {
    const math::Transform placement{.translation = {1, 0.25f, 2}};
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}, placement};
    const JointIndex hips = joint(scene.skeleton, "hips");
    const Vec3 animated_hips{0.2f, 1, 0.1f}; // off center, so the heading turns the offset
    scene.animated.translations()[hips] = animated_hips;
    scene.run_frames(1); // the fall starts from this pose
    const math::Quat heading = math::from_axis_angle(math::axis::y, 0.7f);
    const math::Transform motion{.translation = {0.5f, -0.75f, -1},
                                 .rotation = heading * math::from_axis_angle(math::axis::x, math::k_half_pi)};
    scene.lie(motion, k_settle_time);
    REQUIRE(scene.character->get_up());

    const Vec3 lying_root = scene.transforms()[hips].translation;
    Vec3 expected = lying_root - heading * animated_hips;
    expected.y = placement.translation.y;
    CHECK(math::approx_equal(scene.character->placement().translation, expected, k_transform_tolerance));
    CHECK(math::approx_same_rotation(scene.character->placement().rotation, heading, k_transform_tolerance));
    CHECK(scene.character->facing() == anim::Facing::Down);
}

TEST_CASE("Getting up teleports the body along a smoothstep blend from the lying pose, then holds the animation") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt, .get_up_time = 0.5f}}; // 4 frames
    std::ranges::fill(scene.animated.stiffness(), k_animated_stiffness);
    scene.lie(on_back(), k_settle_time);
    SUBCASE("straight after settling") {} // the last frame was a falling one (stiffness capped, not limp)
    SUBCASE("after a lying frame") {
        scene.run_frames(1);
    }
    const math::Transform lying_root = scene.transforms()[0];
    REQUIRE(scene.character->get_up());
    const math::Transform placement = scene.character->placement();
    const math::Transform from = math::inverse(placement) * lying_root; // the root joint's local = model transform
    const math::Transform to = scene.animated.local(0);

    // smoothstep(0, 0.5, t) at t = 1/8, 2/8, 3/8, 4/8; every body's stiffness rises from limp to the animation's.
    constexpr std::array k_progress{0.15625f, 0.5f, 0.84375f, 1.0f};
    for (std::size_t frame = 0; frame < k_progress.size(); ++frame) {
        CAPTURE(frame);
        scene.run_frames(1);
        REQUIRE(scene.teleport_count() == frame + 1);
        const math::Transform expected = placement * math::lerp(from, to, k_progress[frame]);
        CHECK(math::approx_equal(scene.transforms()[0], expected, k_transform_tolerance));
        CHECK(std::ranges::all_of(scene.drive(), [&](const physics::PartDrive& body) {
            return body.strength == k_animated_stiffness * k_progress[frame];
        }));
        CHECK(scene.character->state() == (frame + 1 < k_progress.size() ? State::GettingUp : State::Animated));
    }
    const auto model = model_of(scene.skeleton, scene.animated);
    for (JointIndex i = 0; i < scene.skeleton.joint_count(); ++i) {
        CAPTURE(i);
        CHECK(math::approx_equal(scene.transforms()[i], placement * model[i], k_transform_tolerance));
    }
    scene.run_frames(1); // animated: driven, no longer placed
    CHECK(scene.teleport_count() == k_progress.size());
    CHECK(math::approx_equal(scene.drive()[0].target, placement * model[0], k_transform_tolerance));
}

TEST_CASE("Without get_up_time the character is animated again on the first frame of getting up") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt, .get_up_time = 0.0f}};
    scene.lie(on_back(), k_settle_time);
    REQUIRE(scene.character->get_up());
    scene.run_frames(1);
    CHECK(scene.character->state() == State::Animated);
    CHECK(scene.teleport_count() == 1);
}

TEST_CASE("Getting up: a light hit is absorbed, a knock-down hit or fall() drops the character again") {
    constexpr anim::ReactionOptions k_options{.settle_time = k_settle_time, .get_up_delay = std::nullopt};
    Scene absorbed{k_options};
    Scene knocked{k_options};
    Scene felled{k_options};
    for (Scene* scene : {&absorbed, &knocked, &felled}) {
        scene->lie(on_back(), k_settle_time);
        REQUIRE(scene->character->get_up());
        scene->run_frames(1);
    }
    const JointIndex head = joint(absorbed.skeleton, "head");

    absorbed.character->hit(head, k_light_push);
    CHECK(absorbed.character->state() == State::GettingUp);
    CHECK(absorbed.character->hit_factor(head) == 1.0f);
    CHECK(absorbed.velocity(head) != Vec3{}); // still pushed

    knocked.character->hit(head, {0, 0, -2 * knocked.character->mass()}); // 2 m/s: past knock_down_speed (1)
    CHECK(knocked.character->state() == State::Falling);
    CHECK(knocked.velocity(head) != Vec3{});

    felled.character->fall();
    CHECK(felled.character->state() == State::Falling);
    felled.set_max_speed(5.0f);
    felled.run_frames(1);
    CHECK(felled.drive()[0].strength == 0.0f); // released again
}

TEST_CASE("Falling and lying characters are only pushed by hits") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}};
    const JointIndex head = joint(scene.skeleton, "head");
    const Vec3 knock_down{0, 0, -2 * scene.character->mass()};
    const Vec3 pushed = knock_down / scene.world.mass(scene.part_body(head));
    scene.character->fall();
    scene.character->hit(head, knock_down);
    CHECK(scene.character->state() == State::Falling);
    CHECK(scene.character->hit_factor(head) == 1.0f);
    CHECK(math::approx_equal(scene.velocity(head), pushed, 1e-5f));
    scene.lie(on_back(), k_settle_time); // at rest again
    scene.character->hit(head, knock_down);
    CHECK(scene.character->state() == State::Lying);
    CHECK(scene.character->hit_factor(head) == 1.0f);
    CHECK(math::approx_equal(scene.velocity(head), pushed, 1e-5f));
}

TEST_CASE("set_placement is ignored unless animated") {
    Scene scene{{.settle_time = k_settle_time, .get_up_delay = std::nullopt}};
    const math::Transform start = scene.character->placement();
    const math::Transform elsewhere{.translation = {3, 0, 3}};
    scene.character->fall();
    scene.character->set_placement(elsewhere);
    CHECK(scene.character->placement() == start);
    scene.lie(on_back(), k_settle_time);
    scene.character->set_placement(elsewhere);
    CHECK(scene.character->placement() == start);
    REQUIRE(scene.character->get_up());
    const math::Transform getting_up = scene.character->placement();
    scene.character->set_placement(elsewhere);
    CHECK(scene.character->placement() == getting_up);
}
