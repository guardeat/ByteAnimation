// physics module: reactions (hits with stiffness dips and recovery, knock-downs, lying, getting up).

#include "support/skeletons.hpp"

#include <bytee/anim/physics_world.hpp>
#include <bytee/anim/reactions.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <concepts>
#include <optional>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Vec3;

namespace {

constexpr float k_frame = 1.0f / 60.0f;

anim::JointIndex joint(const anim::Skeleton& skeleton, const char* name) {
    return *skeleton.find_joint(name);
}

// A humanoid held just above the ground (its foot capsules clear it) at `placement`, reacting.
struct Scene {
    anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::PhysicsWorld world;
    anim::Pose animated{skeleton}; // the rest pose: standing, arms out
    std::optional<anim::Reactions> reactions;

    explicit Scene(const anim::ReactionOptions& options = {},
                   const math::Transform& placement = {.translation = {0, 0.4f, 0}}) {
        world.add_ground(0.0f);
        const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
        reactions.emplace(*world.create_ragdoll(skeleton, desc, placement, animated), skeleton, placement, options);
    }

    // Runs frames until `done` or `seconds` pass; returns whether `done` happened.
    template <class Done_>
        requires std::predicate<Done_>
    bool run(float seconds, Done_ done) {
        for (float t = 0.0f; t < seconds; t += k_frame) {
            reactions->drive(animated, k_frame);
            world.step(k_frame);
            if (done()) {
                return true;
            }
        }
        return false;
    }
    void run(float seconds) {
        run(seconds, [] { return false; });
    }
    [[nodiscard]] anim::Pose pose() const {
        anim::Pose out{skeleton};
        reactions->read_pose(out);
        return out;
    }
};

float max_rotation_error(const anim::Pose& a, const anim::Pose& b) {
    float worst = 0.0f;
    for (anim::JointIndex i = 0; i < a.joint_count(); ++i) {
        worst = std::max(worst, math::angle_between(a.rotations()[i], b.rotations()[i]));
    }
    return worst;
}

} // namespace

TEST_CASE("Untouched, a reacting character shows its animation") {
    Scene scene;
    scene.run(1.0f);
    CHECK(scene.reactions->state() == anim::ReactionState::Animated);
    CHECK(max_rotation_error(scene.pose(), scene.animated) < 1e-4f); // stiffness 1 everywhere: blended back fully
    CHECK(math::approx_equal(scene.pose().translations()[joint(scene.skeleton, "hips")], Vec3{0, 1, 0}, 1e-4f));
}

TEST_CASE("A light hit dips stiffness around the joint, staggers the body, and recovers") {
    Scene scene{{.hit_stiffness = 0.1f, .hit_spread = 0.5f, .recovery_time = 0.6f}};
    const anim::Skeleton& skeleton = scene.skeleton;
    scene.run(0.2f);
    scene.reactions->hit(joint(skeleton, "head"), {0, 0, -8}); // ~0.11 m/s for 70 kg: a stagger
    CHECK(scene.reactions->state() == anim::ReactionState::Animated);
    CHECK(scene.reactions->hit_stiffness(joint(skeleton, "head")) == doctest::Approx(0.1f));
    CHECK(scene.reactions->hit_stiffness(joint(skeleton, "spine")) == doctest::Approx(0.55f)); // one joint away
    CHECK(scene.reactions->hit_stiffness(joint(skeleton, "hips")) == doctest::Approx(0.775f));
    CHECK(scene.reactions->hit_stiffness(joint(skeleton, "left_foot")) == doctest::Approx(1.0f - 0.9f / 32.0f));

    scene.run(0.15f);
    const float staggered = max_rotation_error(scene.pose(), scene.animated);
    CHECK(staggered > 0.02f); // the weakened joints show the push
    scene.run(1.5f);
    CHECK(scene.reactions->hit_stiffness(joint(skeleton, "head")) == 1.0f);
    CHECK(max_rotation_error(scene.pose(), scene.animated) < 1e-4f);
    CHECK(scene.reactions->state() == anim::ReactionState::Animated);
}

TEST_CASE("A hard hit knocks the character down; it lies, then gets up where it fell") {
    Scene scene{{.get_up_delay = 0.5f, .get_up_time = 0.5f}};
    const anim::Skeleton& skeleton = scene.skeleton;
    scene.run(0.2f);
    scene.reactions->hit(joint(skeleton, "head"), {0, 0, -120}); // ~1.7 m/s for 70 kg
    CHECK(scene.reactions->state() == anim::ReactionState::Falling);

    REQUIRE(scene.run(8.0f, [&] { return scene.reactions->state() == anim::ReactionState::Lying; }));
    // Pushed backward (-Z) at the head: it lies on its back, the hips near the ground.
    CHECK(scene.reactions->facing() == anim::Facing::Up);
    CHECK(scene.pose().translations()[joint(skeleton, "hips")].y < 0.5f);

    REQUIRE(scene.run(1.0f, [&] { return scene.reactions->state() == anim::ReactionState::GettingUp; }));
    const math::Transform placement = scene.reactions->placement();
    CHECK(placement.translation.z < -0.3f);                                              // it gets up where it fell
    CHECK(placement.translation.y == doctest::Approx(0.4f));                             // at the same height
    CHECK(math::approx_equal(placement.rotation * math::axis::y, math::axis::y, 1e-4f)); // upright

    REQUIRE(scene.run(1.0f, [&] { return scene.reactions->state() == anim::ReactionState::Animated; }));
    scene.run(0.5f);
    CHECK(max_rotation_error(scene.pose(), scene.animated) < 0.02f);
}

TEST_CASE("fall() drops the character; get_up() waits for lying, or for the caller") {
    Scene scene{{.get_up_delay = std::nullopt}};
    CHECK_FALSE(scene.reactions->get_up()); // standing
    scene.reactions->fall();
    CHECK(scene.reactions->state() == anim::ReactionState::Falling);
    CHECK_FALSE(scene.reactions->get_up()); // still falling
    REQUIRE(scene.run(8.0f, [&] { return scene.reactions->state() == anim::ReactionState::Lying; }));
    scene.run(3.0f);
    CHECK(scene.reactions->state() == anim::ReactionState::Lying); // no automatic getting up
    CHECK(scene.reactions->get_up());
    CHECK(scene.reactions->state() == anim::ReactionState::GettingUp);
}
