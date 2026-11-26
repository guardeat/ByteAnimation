// physics module: the world itself (fixed steps, the per-call cap, leftover time, static boxes) and ragdolls as
// members of it (bodies added and removed, several ragdolls side by side, the ragdoll's own measures).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/jolt_world.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <optional>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;
using bytee::tests::k_frame;
using bytee::tests::model_of;
using bytee::tests::step_for;
using math::Vec3;

namespace {

Vec3 hips_in_world(const anim::Skeleton& skeleton, const anim::detail::Ragdoll& ragdoll,
                   const math::Transform& placement) {
    return bytee::tests::joint_in_world(skeleton, ragdoll, placement, joint(skeleton, "hips"));
}

} // namespace

TEST_CASE("step() runs whole fixed steps, carries leftover time and runs at most 8 steps per call") {
    anim::JoltWorld world;
    CHECK(world.time_step() == k_frame); // the default: 60 Hz
    const float dt = world.time_step();
    CHECK(world.step(dt) == 1);
    CHECK(world.step(0.5f * dt) == 0); // half a step is owed...
    CHECK(world.step(0.5f * dt) == 1); // ...and paid with the next half
    CHECK(world.step(-1.0f) == 0);     // negative time is ignored
    CHECK(world.step(0.0f) == 0);

    // A step of a quarter second keeps every sum below exact in binary floating point.
    anim::JoltWorld coarse{{.time_step = 0.25f}};
    CHECK(coarse.time_step() == 0.25f);
    CHECK(coarse.step(0.75f) == 3);
    CHECK(coarse.step(0.125f) == 0);
    CHECK(coarse.step(0.125f) == 1);
    // A 10 s hitch runs the cap of 8 steps and drops the rest of the backlog, except one step still owed.
    CHECK(coarse.step(10.0f) == 8);
    CHECK(coarse.step(0.0f) == 1);
    CHECK(coarse.step(0.0f) == 0);
    // A time step that is not positive is a programmer error (asserted; see the death tests).
}

TEST_CASE("Destroying a ragdoll removes its bodies and its root anchor from the world") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    anim::JoltWorld world;
    REQUIRE(world.add_ground(0.0f).has_value());
    const std::size_t static_bodies = world.body_count(); // the ground
    CHECK(static_bodies == 1);
    {
        const anim::detail::Ragdoll ragdoll =
            *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
        CHECK(world.body_count() == static_bodies + desc.parts.size()); // the anchor is a constraint, not a body
        step_for(world, 0.25f);
    }
    CHECK(world.body_count() == static_bodies);

    // Replacing a ragdoll by assignment removes the old one's bodies too.
    std::optional<anim::detail::Ragdoll> ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    *ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    CHECK(world.body_count() == static_bodies + desc.parts.size());

    // The world keeps simulating with a fresh ragdoll: its root anchor holds it where it was created (the anchors of
    // the destroyed ragdolls are gone with them, so stepping touches no removed body).
    const math::Transform placement{.translation = {0, 0.5f, 0}};
    ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, placement, anim::Pose{skeleton});
    CHECK(world.body_count() == static_bodies + desc.parts.size());
    for (int frame = 0; frame < bytee::tests::frames_in(1.0f); ++frame) {
        ragdoll->drive(anim::Pose{skeleton}, placement);
        world.step(k_frame);
    }
    // Held by the root's 20 Hz motors: it sags millimeters, never centimeters.
    constexpr float k_held_sag = 0.015f;
    CHECK(math::approx_equal(hips_in_world(skeleton, *ragdoll, placement), Vec3{0, 1.5f, 0}, k_held_sag));
    ragdoll.reset();
    CHECK(world.body_count() == static_bodies);
}

TEST_CASE("Two ragdolls far apart in one world fall independently, as each would alone") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    const math::Transform left{.translation = {-5, 0.5f, 0}};
    const math::Transform right{.translation = {5, 0.5f, 0}};

    anim::JoltWorld shared;
    REQUIRE(shared.add_ground(0.0f).has_value());
    const anim::detail::Ragdoll a = *anim::detail::Ragdoll::create(shared, skeleton, desc, left, anim::Pose{skeleton});
    anim::detail::Ragdoll b = *anim::detail::Ragdoll::create(shared, skeleton, desc, right, anim::Pose{skeleton});
    b.add_impulse(joint(skeleton, "head"), {0, 0, -30}); // only b is pushed

    anim::JoltWorld alone;
    REQUIRE(alone.add_ground(0.0f).has_value());
    const anim::detail::Ragdoll lone =
        *anim::detail::Ragdoll::create(alone, skeleton, desc, left, anim::Pose{skeleton});

    step_for(shared, 4.0f);
    step_for(alone, 4.0f);
    const Vec3 hips_a = hips_in_world(skeleton, a, left);
    const Vec3 hips_b = hips_in_world(skeleton, b, right);
    CHECK(hips_a.y < 0.6f); // both fell from 1.5 m to the ground
    CHECK(hips_b.y < 0.6f);
    // b was pushed backward at the head: its head lands well behind where it stood. (Not compared with a, which
    // falls in whatever direction float noise tips it; and a body falling backward slides its hips forward.)
    const Vec3 head_b = bytee::tests::joint_in_world(skeleton, b, right, joint(skeleton, "head"));
    CHECK(head_b.z < right.translation.z - 0.2f);
    // Separate islands: a moved exactly as the same ragdoll alone in a world (same inputs, deterministic steps).
    constexpr float k_same = 1e-4f; // meters; float noise only
    CHECK(math::approx_equal(hips_a, hips_in_world(skeleton, lone, left), k_same));
}

TEST_CASE("A full world refuses scenery and ragdolls with CapacityExceeded and stays as it was") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    anim::JoltWorld world{{.max_bodies = 3}};
    REQUIRE(world.add_ground(0.0f).has_value());
    REQUIRE(world.add_box({.translation = {0, 0.5f, 0}}, {1, 0.5f, 1}).has_value());
    // One body left: the ragdoll needs one per part. The bodies it made before running out are removed again.
    REQUIRE(desc.parts.size() > 1);
    const anim::Result<anim::detail::Ragdoll> ragdoll =
        anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    REQUIRE_FALSE(ragdoll.has_value());
    CHECK(ragdoll.error().code == anim::ErrorCode::CapacityExceeded);
    CHECK(world.body_count() == 2);

    REQUIRE(world.add_box({.translation = {3, 0.5f, 0}}, {1, 0.5f, 1}).has_value());
    CHECK(world.body_count() == 3);
    const anim::Result<void> box = world.add_box({.translation = {-3, 0.5f, 0}}, {1, 0.5f, 1});
    REQUIRE_FALSE(box.has_value());
    CHECK(box.error().code == anim::ErrorCode::CapacityExceeded);
    const anim::Result<void> ground = world.add_ground(-1.0f);
    REQUIRE_FALSE(ground.has_value());
    CHECK(ground.error().code == anim::ErrorCode::CapacityExceeded);
    CHECK(world.body_count() == 3);
    CHECK(world.step(k_frame) == 1); // a full world still steps
}

TEST_CASE("A ragdoll dropped on a box comes to rest on top of it") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    anim::JoltWorld world;
    REQUIRE(world.add_ground(0.0f).has_value());
    constexpr float k_top = 0.5f;
    // Wide enough that the body toppling from its feet (1.65 m tall) still lands on it.
    REQUIRE(world.add_box({.translation = {0, 0.5f * k_top, 0}}, {2.5f, 0.5f * k_top, 2.5f}).has_value());
    CHECK(world.body_count() == 2);
    const math::Transform placement{.translation = {0, 1.0f, 0}}; // the feet start above the box
    anim::detail::Ragdoll ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, desc, placement, anim::Pose{skeleton});
    step_for(world, 4.0f);

    anim::Pose pose{skeleton};
    ragdoll.read_pose(pose, placement);
    const std::vector<math::Transform> model = model_of(skeleton, pose);
    CHECK(hips_in_world(skeleton, ragdoll, placement).y < k_top + 0.3f); // it fell over...
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CAPTURE(skeleton.name(i));
        // ...onto the box: every joint above its top (joints sit inside capsules, so above it by about a radius).
        CHECK(model[i].translation.y + placement.translation.y > k_top);
    }
}

TEST_CASE("A ragdoll reports its parts' joints, mass, scale and fastest part") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton, {.meters_per_unit = 0.5f, .total_mass = 80.0f});
    anim::JoltWorld world{{.gravity = {}}};
    anim::detail::Ragdoll ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    REQUIRE(ragdoll.part_count() == desc.parts.size());
    for (std::size_t part = 0; part < desc.parts.size(); ++part) {
        CHECK(ragdoll.part_joint(part) == desc.parts[part].joint);
        CHECK(ragdoll.part_of(desc.parts[part].joint) == part);
    }
    CHECK(ragdoll.part_joint(0) == joint(skeleton, "hips"));
    CHECK(ragdoll.mass() == doctest::Approx(80.0f));
    CHECK(ragdoll.meters_per_unit() == 0.5f);

    CHECK(ragdoll.max_speed() == 0.0f); // created at rest
    CHECK_FALSE(ragdoll.is_asleep());   // new bodies start awake
    ragdoll.add_impulse(joint(skeleton, "head"), {4, 0, 0});
    world.step(k_frame);
    CHECK(ragdoll.max_speed() > 0.1f); // the pushed head moves
}
