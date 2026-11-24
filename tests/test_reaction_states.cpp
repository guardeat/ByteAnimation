// physics module: reactions in every state (falling on the front, moving the character, hits and falls while falling
// or getting up, instant recovery and get-up, sleeping while lying).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"

#include <bytee/anim/reactions.hpp>

#include <doctest/doctest.h>

#include <optional>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;
using bytee::tests::joint_in_world;
using math::Vec3;
using Scene = bytee::tests::ReactionScene;
using State = anim::ReactionState;

namespace {

constexpr float k_lie_down_time = 8.0f;  // seconds: falling and settling takes about 2; generous
constexpr Vec3 k_knock_down{0, 0, -120}; // N·s at the head: ~1.7 m/s for 70 kg, past knock_down_speed (1 m/s)
constexpr Vec3 k_light_push{0, 0, -8};   // N·s at the head: ~0.11 m/s for 70 kg, a stagger

// Knocks the scene's character down, lets it come to rest and starts getting up.
void start_getting_up(Scene& scene) {
    scene.reactions->fall();
    REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
    REQUIRE(scene.reactions->get_up());
}

} // namespace

TEST_CASE("Pushed forward at the head, the character lands on its front and gets up there") {
    Scene scene{{.get_up_delay = std::nullopt}};
    scene.run(0.2f);
    scene.reactions->hit(joint(scene.skeleton, "head"), -k_knock_down); // forward is +Z
    REQUIRE(scene.reactions->state() == State::Falling);
    REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
    CHECK(scene.reactions->facing() == anim::Facing::Down);

    REQUIRE(scene.reactions->get_up());
    CHECK(scene.reactions->facing() == anim::Facing::Down);
    const math::Transform placement = scene.reactions->placement();
    CHECK(placement.translation.z > 0.3f);                                               // where it fell: in front
    CHECK(placement.translation.y == doctest::Approx(0.4f));                             // the height kept
    CHECK(math::approx_equal(placement.rotation * math::axis::y, math::axis::y, 1e-4f)); // upright
}

TEST_CASE("set_placement moves a held character, and is ignored while falling") {
    Scene scene;
    scene.run(0.2f);
    const math::Transform moved{.translation = {0.5f, 0.4f, 0}};
    scene.reactions->set_placement(moved);
    CHECK(scene.reactions->placement() == moved);
    scene.run(1.0f);
    // The root's motors pulled the body to the new place (sagging millimeters under its weight).
    constexpr float k_held_sag = 0.015f;
    const anim::JointIndex hips = joint(scene.skeleton, "hips");
    CHECK(math::approx_equal(joint_in_world(scene.skeleton, scene.reactions->ragdoll(), moved, hips),
                             Vec3{0.5f, 1.4f, 0}, k_held_sag));

    scene.reactions->fall();
    scene.reactions->set_placement({.translation = {3, 0.4f, 0}});
    CHECK(scene.reactions->placement() == moved);
}

TEST_CASE("Hits while falling only push; a knock-down hit does not restart the fall") {
    Scene pushed;
    Scene untouched;
    pushed.reactions->fall();
    untouched.reactions->fall();
    pushed.run(0.1f);
    untouched.run(0.1f);
    const anim::JointIndex head = joint(pushed.skeleton, "head");
    pushed.reactions->hit(head, k_light_push);
    CHECK(pushed.reactions->state() == State::Falling);
    CHECK(pushed.reactions->hit_stiffness(head) == 1.0f); // no stiffness dip
    pushed.reactions->hit(head, k_knock_down);
    CHECK(pushed.reactions->state() == State::Falling);
    pushed.run(0.2f);
    untouched.run(0.2f);
    // Same inputs except the pushes (deterministic steps): the pushed head moved backward.
    const auto head_z = [&](const Scene& scene) {
        return joint_in_world(scene.skeleton, scene.reactions->ragdoll(), scene.reactions->placement(), head).z;
    };
    CHECK(head_z(pushed) < head_z(untouched) - 0.05f);
}

TEST_CASE("While getting up, hits neither dip stiffness nor knock down; fall() drops the character again") {
    Scene scene{{.get_up_delay = std::nullopt, .get_up_time = 1.0f}};
    start_getting_up(scene);
    const anim::JointIndex head = joint(scene.skeleton, "head");
    // Pins current behaviour; R3 changes it: hit() ignores every state but Animated, even a knock-down hit, while
    // fall() also works from GettingUp; and getting up places the ragdoll every frame, so the push is erased.
    scene.reactions->hit(head, k_knock_down);
    CHECK(scene.reactions->state() == State::GettingUp);
    CHECK(scene.reactions->hit_stiffness(head) == 1.0f);
    scene.run(0.1f);
    CHECK(scene.reactions->state() == State::GettingUp);

    scene.reactions->fall();
    CHECK(scene.reactions->state() == State::Falling);
    CHECK(scene.run_until(State::Lying, k_lie_down_time));
}

TEST_CASE("Zero recovery time undoes a hit's dip on the next frame") {
    Scene scene{{.hit_stiffness = 0.1f, .recovery_time = 0.0f}};
    scene.run(0.2f);
    const anim::JointIndex head = joint(scene.skeleton, "head");
    scene.reactions->hit(head, k_light_push);
    CHECK(scene.reactions->hit_stiffness(head) == doctest::Approx(0.1f));
    scene.run(bytee::tests::k_frame);
    // Pins current behaviour: the dip recovers before it is applied, so the drive never sees it (no stagger).
    CHECK(scene.reactions->hit_stiffness(head) == 1.0f);
    CHECK(scene.reactions->state() == State::Animated);
}

TEST_CASE("Zero get-up time snaps back to the animation on the next frame") {
    Scene scene{{.get_up_delay = std::nullopt, .get_up_time = 0.0f}};
    start_getting_up(scene);
    CHECK(scene.reactions->state() == State::GettingUp);
    scene.run(bytee::tests::k_frame);
    CHECK(scene.reactions->state() == State::Animated);
    CHECK(bytee::tests::max_rotation_error(scene.pose(), scene.animated) < 1e-4f);
}

TEST_CASE("A lying character with muscle tone never sleeps; a limp one does") {
    // Seconds lying to wait for sleep: the limp body creeps at about Jolt's sleep threshold (0.03 m/s) for several
    // seconds before it stops, so this is generous.
    constexpr float k_patience = 15.0f;
    const auto sleeps = [&](float fall_stiffness) {
        Scene scene{{.fall_stiffness = fall_stiffness, .get_up_delay = std::nullopt}};
        scene.reactions->fall();
        REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
        return scene.run(k_patience, [&] { return !scene.reactions->ragdoll().is_active(); });
    };
    // Pins current behaviour; R3 changes it: drive() activates the ragdoll whenever any motor is on, so muscle tone
    // (fall_stiffness > 0) keeps a body at rest awake forever.
    CHECK_FALSE(sleeps(0.15f));
    CHECK(sleeps(0.0f));
}
