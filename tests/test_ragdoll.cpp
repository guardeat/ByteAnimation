// physics module: ragdoll descriptions from skeletons, ragdolls in a physics world (falling, staying connected,
// reading poses back, impulses).

#include "support/joints.hpp"
#include "support/physics.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
namespace physics = bytee::physics;
using bytee::tests::joint;
using bytee::tests::model_of;
using math::Vec3;

TEST_CASE("A ragdoll desc puts a capsule on every long bone, from the pelvis down") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Result<anim::RagdollDesc> desc = anim::make_ragdoll_desc(skeleton);
    REQUIRE(desc.has_value());
    CHECK(desc->skeleton_fingerprint == skeleton.fingerprint());
    // Every joint of the humanoid has a part: hips, spine, head, both arms, both legs, knees and feet.
    CHECK(desc->parts.size() == skeleton.joint_count());
    CHECK(desc->parts[0].joint == joint(skeleton, "hips"));
    CHECK_FALSE(desc->parts[0].parent.has_value());
    float mass = 0.0f;
    for (std::size_t i = 0; i < desc->parts.size(); ++i) {
        const anim::RagdollPart& part = desc->parts[i];
        CAPTURE(skeleton.name(part.joint));
        CHECK(part.radius > 0.0f);
        CHECK(part.mass > 0.0f);
        CHECK(math::distance(part.from, part.to) > 0.0f);
        if (i > 0) {
            REQUIRE(part.parent.has_value());
            CHECK(*part.parent < i);
            CHECK(desc->parts[*part.parent].joint == skeleton.parent(part.joint));
        }
        mass += part.mass;
    }
    CHECK(mass == doctest::Approx(70.0f));
    // The thigh runs from the hip joint to the knee: 0.45 down.
    const anim::RagdollPart& thigh = desc->parts[std::size_t{joint(skeleton, "left_leg")}];
    CHECK(math::approx_equal(thigh.to, Vec3{0, -0.45f, 0}, 1e-5f));

    // A plain chain has no pelvis.
    const anim::Skeleton chain = bytee::tests::chain(4, {.translation = {0, 1, 0}});
    CHECK(anim::make_ragdoll_desc(chain).error().message == "ragdoll: the skeleton has no branching joint (no pelvis)");
    CHECK(anim::make_ragdoll_desc(chain).error().code == anim::ErrorCode::InvalidData);
    // Every bone shorter than the minimum: no body at all.
    const anim::Result<anim::RagdollDesc> tiny = anim::make_ragdoll_desc(skeleton, {.min_bone_fraction = 2.0f});
    REQUIRE_FALSE(tiny.has_value());
    CHECK(tiny.error().code == anim::ErrorCode::InvalidData);
    CHECK(tiny.error().message == "ragdoll: no bone is long enough for a body");
}

TEST_CASE("A ragdoll starts at the given pose and reads it back unchanged") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = bytee::tests::make_world();
    anim::Pose pose{skeleton};
    pose.rotations()[joint(skeleton, "left_knee")] = math::from_axis_angle(math::axis::x, 0.5f);
    const math::Transform placement{.translation = {2, 0.5f, -1},
                                    .rotation = math::from_axis_angle(math::axis::y, 0.7f)};
    anim::Result<anim::detail::Ragdoll> ragdoll = anim::detail::Ragdoll::create(world, skeleton, desc, placement, pose);
    REQUIRE(ragdoll.has_value());
    CHECK(ragdoll->part_count() == desc.parts.size());
    CHECK(world.body_count() == desc.parts.size());
    anim::Pose read{skeleton};
    ragdoll->read_pose(read, placement);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CAPTURE(skeleton.name(i));
        CHECK(math::approx_equal(read.local(i), pose.local(i), 1e-4f));
    }
}

TEST_CASE("A dropped ragdoll falls, lands on the ground and stays in one piece") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = bytee::tests::make_world();
    REQUIRE(bytee::tests::add_ground(world).has_value());
    const math::Transform placement{.translation = {0, 0.5f, 0}};
    anim::detail::Ragdoll ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, desc, placement, anim::Pose{skeleton});
    const std::vector<math::Transform> rest = model_of(skeleton, anim::Pose{skeleton});

    for (int frame = 0; frame < 240; ++frame) { // 4 s
        world.step(1.0f / 60.0f);
    }
    anim::Pose pose{skeleton};
    ragdoll.read_pose(pose, placement);
    const std::vector<math::Transform> model = model_of(skeleton, pose);
    const anim::JointIndex hips = joint(skeleton, "hips");
    // It fell: the hips (1.5 m up in world space at the start) are now close to the ground.
    CHECK(model[hips].translation.y + placement.translation.y < 0.6f);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CAPTURE(skeleton.name(i));
        // Nothing sank through the ground (joints are inside capsules, a little above it).
        CHECK(model[i].translation.y + placement.translation.y > -0.02f);
        // Bones kept their lengths (the joints held together).
        const anim::JointIndex parent = skeleton.parent(i);
        if (parent != anim::k_no_parent) {
            const float rest_length = math::distance(rest[i].translation, rest[parent].translation);
            CHECK(math::distance(model[i].translation, model[parent].translation) ==
                  doctest::Approx(rest_length).epsilon(0.03));
        }
    }
}

TEST_CASE("Impulses push the part they hit") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    const auto head_after = [&](Vec3 impulse) {
        physics::World world = bytee::tests::make_world({});
        anim::detail::Ragdoll ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
        ragdoll.add_impulse(joint(skeleton, "head"), impulse);
        for (int frame = 0; frame < 20; ++frame) {
            world.step(1.0f / 60.0f);
        }
        anim::Pose pose{skeleton};
        ragdoll.read_pose(pose, {});
        return model_of(skeleton, pose)[joint(skeleton, "head")].translation;
    };
    const Vec3 still = head_after({});
    const Vec3 pushed = head_after({0, 0, -20});
    CHECK(math::approx_equal(still, Vec3{0, 1.65f, 0}, 1e-3f)); // no gravity, no push: nothing moves
    CHECK(pushed.z < still.z - 0.05f);
}

TEST_CASE("Ragdolls are refused for other skeletons, and set_pose teleports") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Skeleton other = bytee::tests::chain(11, {});
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    physics::World world = bytee::tests::make_world();
    CHECK(anim::detail::Ragdoll::create(world, other, desc, {}, anim::Pose{other}).error().message ==
          "ragdoll desc: made for another skeleton");

    anim::detail::Ragdoll ragdoll = *anim::detail::Ragdoll::create(world, skeleton, desc, {}, anim::Pose{skeleton});
    for (int frame = 0; frame < 30; ++frame) {
        world.step(1.0f / 60.0f);
    }
    ragdoll.set_pose(anim::Pose{skeleton}, {.translation = {0, 3, 0}});
    anim::Pose pose{skeleton};
    ragdoll.read_pose(pose, {.translation = {0, 3, 0}});
    CHECK(math::approx_equal(model_of(skeleton, pose)[joint(skeleton, "hips")].translation, Vec3{0, 1, 0}, 1e-4f));
    CHECK(ragdoll.part_of(joint(skeleton, "left_foot")) == std::size_t{joint(skeleton, "left_foot")});
}
