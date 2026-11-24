// physics module: reactions in every state (falling on the front, moving the character, hits and falls while falling
// or getting up, instant recovery and get-up, sleeping while lying).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"

#include <bytee/anim/physical_character.hpp>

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
    scene.character->fall();
    REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
    REQUIRE(scene.character->get_up());
}

} // namespace

TEST_CASE("Pushed forward at the head, the character lands on its front and gets up there") {
    Scene scene{{.get_up_delay = std::nullopt}};
    scene.run(0.2f);
    scene.character->hit(joint(scene.skeleton, "head"), -k_knock_down); // forward is +Z
    REQUIRE(scene.character->state() == State::Falling);
    REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
    CHECK(scene.character->facing() == anim::Facing::Down);

    REQUIRE(scene.character->get_up());
    CHECK(scene.character->facing() == anim::Facing::Down);
    const math::Transform placement = scene.character->placement();
    CHECK(placement.translation.z > 0.3f);                                               // where it fell: in front
    CHECK(placement.translation.y == doctest::Approx(0.4f));                             // the height kept
    CHECK(math::approx_equal(placement.rotation * math::axis::y, math::axis::y, 1e-4f)); // upright
}

TEST_CASE("set_placement moves a held character, and is ignored while falling") {
    Scene scene;
    scene.run(0.2f);
    const math::Transform moved{.translation = {0.5f, 0.4f, 0}};
    scene.character->set_placement(moved);
    CHECK(scene.character->placement() == moved);
    scene.run(1.0f);
    // The root's motors pulled the body to the new place (sagging millimeters under its weight).
    constexpr float k_held_sag = 0.015f;
    const anim::JointIndex hips = joint(scene.skeleton, "hips");
    CHECK(math::approx_equal(scene.joint_in_world(hips), Vec3{0.5f, 1.4f, 0}, k_held_sag));

    scene.character->fall();
    scene.character->set_placement({.translation = {3, 0.4f, 0}});
    CHECK(scene.character->placement() == moved);
}

TEST_CASE("Hits while falling only push; a knock-down hit does not restart the fall") {
    Scene pushed;
    Scene untouched;
    pushed.character->fall();
    untouched.character->fall();
    pushed.run(0.1f);
    untouched.run(0.1f);
    const anim::JointIndex head = joint(pushed.skeleton, "head");
    pushed.character->hit(head, k_light_push);
    CHECK(pushed.character->state() == State::Falling);
    CHECK(pushed.character->hit_factor(head) == 1.0f); // no stiffness dip
    pushed.character->hit(head, k_knock_down);
    CHECK(pushed.character->state() == State::Falling);
    pushed.run(0.2f);
    untouched.run(0.2f);
    // Same inputs except the pushes (deterministic steps): the pushed head moved backward.
    const auto head_z = [&](const Scene& scene) { return scene.joint_in_world(head).z; };
    CHECK(head_z(pushed) < head_z(untouched) - 0.05f);
}

TEST_CASE("While getting up, a light hit is absorbed and a hard one knocks the character back down") {
    Scene scene{{.get_up_delay = std::nullopt, .get_up_time = 1.0f}};
    start_getting_up(scene);
    const anim::JointIndex head = joint(scene.skeleton, "head");
    scene.character->hit(head, k_light_push); // the get-up blend places the ragdoll every frame: nothing to dip
    CHECK(scene.character->state() == State::GettingUp);
    CHECK(scene.character->hit_factor(head) == 1.0f);
    scene.run(0.1f);
    CHECK(scene.character->state() == State::GettingUp);

    scene.character->hit(head, k_knock_down);
    CHECK(scene.character->state() == State::Falling);
    CHECK(scene.run_until(State::Lying, k_lie_down_time));
}

TEST_CASE("fall() drops a character that is getting up") {
    Scene scene{{.get_up_delay = std::nullopt, .get_up_time = 1.0f}};
    start_getting_up(scene);
    scene.character->fall();
    CHECK(scene.character->state() == State::Falling);
    CHECK(scene.run_until(State::Lying, k_lie_down_time));
}

TEST_CASE("With zero recovery time a hit's dip lasts exactly the frame it lands") {
    Scene scene{{.hit_stiffness = 0.1f, .recovery_time = 0.0f}};
    scene.run(0.2f);
    const anim::JointIndex head = joint(scene.skeleton, "head");
    scene.character->hit(head, k_light_push);
    CHECK(scene.character->hit_factor(head) == doctest::Approx(0.1f));
    scene.run(bytee::tests::k_frame);
    // The frame's drive used the dip (a hit counts fully for the frame it lands), then it recovered at once.
    CHECK(scene.character->hit_factor(head) == 1.0f);
    CHECK(scene.character->state() == State::Animated);
}

TEST_CASE("Zero get-up time snaps back to the animation on the next frame") {
    Scene scene{{.get_up_delay = std::nullopt, .get_up_time = 0.0f}};
    start_getting_up(scene);
    CHECK(scene.character->state() == State::GettingUp);
    scene.run(bytee::tests::k_frame);
    CHECK(scene.character->state() == State::Animated);
    CHECK(bytee::tests::max_rotation_error(scene.pose(), scene.animated) < 1e-4f);
}

TEST_CASE("A lying character relaxes and sleeps, whatever muscle tone it fell with") {
    // Seconds lying to wait for sleep: the limp body creeps at about Jolt's sleep threshold (0.03 m/s) for several
    // seconds before it stops, so this is generous.
    constexpr float k_patience = 15.0f;
    const auto sleeps = [&](float fall_stiffness) {
        Scene scene{{.fall_stiffness = fall_stiffness, .get_up_delay = std::nullopt}};
        scene.character->fall();
        REQUIRE(scene.run_until(State::Lying, k_lie_down_time));
        return scene.run(k_patience, [&] { return scene.character->is_asleep(); });
    };
    CHECK(sleeps(0.15f)); // lying turns every motor off, so muscle tone does not keep the bodies awake
    CHECK(sleeps(0.0f));
}
