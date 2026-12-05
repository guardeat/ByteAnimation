// physics module: ragdolls as members of a BytePhysics world on Jolt — bodies added and removed, several ragdolls side
// by side, a full world, scenery, sleep, and the ragdoll's own measures.

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <optional>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
namespace physics = bytee::physics;
using bytee::tests::add_box;
using bytee::tests::add_ground;
using bytee::tests::joint;
using bytee::tests::k_frame;
using bytee::tests::make_world;
using bytee::tests::model_of;
using bytee::tests::step_for;
using math::Vec3;

namespace {

Vec3 hips_in_world(const anim::Skeleton& skeleton, const anim::detail::Ragdoll& ragdoll,
                   const math::Transform& placement) {
    return bytee::tests::joint_in_world(skeleton, ragdoll, placement, joint(skeleton, "hips"));
}

} // namespace

TEST_CASE("Destroying a ragdoll removes its bodies from the world") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = make_world();
    REQUIRE(add_ground(world).has_value());
    const std::size_t static_bodies = world.body_count(); // the ground
    CHECK(static_bodies == 1);
    {
        const anim::detail::Ragdoll ragdoll =
            *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
        CHECK(world.body_count() == static_bodies + desc.parts.size());
        CHECK(world.articulation_count() == 1);
        step_for(world, 0.25f);
    }
    CHECK(world.body_count() == static_bodies);
    CHECK(world.articulation_count() == 0);

    // Replacing a ragdoll by assignment removes the old one's bodies too.
    std::optional<anim::detail::Ragdoll> ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    *ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    CHECK(world.body_count() == static_bodies + desc.parts.size());

    // The world keeps simulating with a fresh ragdoll: its root anchor holds it where it was created.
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

    physics::World shared = make_world();
    REQUIRE(add_ground(shared).has_value());
    const anim::detail::Ragdoll a = *anim::detail::Ragdoll::create(shared, skeleton, desc, left, anim::Pose{skeleton});
    anim::detail::Ragdoll b = *anim::detail::Ragdoll::create(shared, skeleton, desc, right, anim::Pose{skeleton});
    b.add_impulse(joint(skeleton, "head"), {0, 0, -30}); // only b is pushed

    physics::World alone = make_world();
    REQUIRE(add_ground(alone).has_value());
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

TEST_CASE("A full world refuses a ragdoll with CapacityExceeded and stays as it was") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = make_world({0.0f, -9.81f, 0.0f}, {.bodies = 3});
    REQUIRE(add_ground(world).has_value());
    REQUIRE(add_box(world, {.translation = {0, 0.5f, 0}}, {1, 0.5f, 1}).has_value());
    // One body left: the ragdoll needs one per part.
    REQUIRE(desc.parts.size() > 1);
    const anim::Result<anim::detail::Ragdoll> ragdoll =
        anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    REQUIRE_FALSE(ragdoll.has_value());
    CHECK(ragdoll.error().code == anim::ErrorCode::CapacityExceeded);
    CHECK(world.body_count() == 2);
    world.step(k_frame); // a world that refused still steps
}

TEST_CASE("A ragdoll dropped on a box comes to rest on top of it") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = make_world();
    REQUIRE(add_ground(world).has_value());
    constexpr float k_top = 0.5f;
    // Wide enough that the body toppling from its feet (1.65 m tall) still lands on it.
    REQUIRE(add_box(world, {.translation = {0, 0.5f * k_top, 0}}, {2.5f, 0.5f * k_top, 2.5f}).has_value());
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

TEST_CASE("A limp ragdoll comes to rest and sleeps; a motor wakes it, a limp drive does not") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = make_world();
    REQUIRE(add_ground(world).has_value());
    anim::detail::Ragdoll ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    bool asleep = false;
    for (int frame = 0; frame < bytee::tests::frames_in(10.0f) && !asleep; ++frame) {
        world.step(k_frame);
        asleep = ragdoll.is_asleep();
    }
    REQUIRE(asleep);
    CHECK(ragdoll.max_speed() < 0.05f);
    anim::Pose limp{skeleton};
    std::ranges::fill(limp.stiffness(), 0.0f);
    ragdoll.drive(limp, {});
    CHECK(ragdoll.is_asleep()); // motors off: nothing to wake for
    ragdoll.drive(anim::Pose{skeleton}, {});
    CHECK_FALSE(ragdoll.is_asleep()); // any motor on wakes it
}

TEST_CASE("A ragdoll reports its parts' joints, mass, scale and fastest part") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton, {.meters_per_unit = 0.5f, .total_mass = 80.0f});
    physics::World world = make_world({});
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
