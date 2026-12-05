// No heap allocation in a physics frame: driving a ragdoll, stepping the world and reading the simulated pose, bare and
// through a PhysicalCharacter (hits, falling), counted by the replaced global operator new after a warm-up frame.
//
// The count covers only our operator new: Jolt allocates through its own hooks (JPH::Allocate, installed by the
// runtime as its default malloc-based allocator), which this test cannot see.

#include "allocation/allocation_counter.hpp"
#include "support/joints.hpp"
#include "support/locomotion.hpp"
#include "support/physics.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <optional>

namespace anim = bytee::anim;
namespace math = bytee::math;
namespace physics = bytee::physics;
using bytee::tests::allocations_of;
using bytee::tests::joint;
using math::Vec3;

namespace {

constexpr float k_frame = 1.0f / 60.0f;
constexpr int k_frames = 180;

// Allocations of the frames' calls into our code and of the world's steps, counted separately.
struct FrameAllocations {
    std::size_t ours = 0;
    std::size_t steps = 0;
};

} // namespace

TEST_CASE("Ragdoll::drive, World::step and Ragdoll::read_pose allocate nothing") {
    const bytee::tests::Locomotion locomotion;
    const anim::Skeleton& skeleton = locomotion.skeleton;
    physics::World world = bytee::tests::make_world();
    REQUIRE(bytee::tests::add_ground(world).has_value());
    const math::Transform placement{.translation = {0, 0.4f, 0}};
    anim::Pose animated{skeleton};
    anim::Pose simulated{skeleton};
    anim::detail::Ragdoll ragdoll =
        *anim::detail::Ragdoll::create(world, skeleton, *anim::make_ragdoll_desc(skeleton), placement, animated);

    FrameAllocations allocations;
    const auto frame = [&](int index) {
        locomotion.walk.sample(static_cast<float>(index) * k_frame, animated);
        allocations.ours += allocations_of([&] { ragdoll.drive(animated, placement); });
        allocations.steps += allocations_of([&] { world.step(k_frame); });
        allocations.ours += allocations_of([&] {
            simulated = animated; // same joint count: copies into the existing buffers
            ragdoll.read_pose(simulated, placement);
        });
    };
    frame(0); // warm-up
    allocations = {};
    for (int index = 1; index < k_frames; ++index) {
        frame(index);
    }
    CHECK(allocations.ours == 0);
    CHECK(allocations.steps == 0);
}

TEST_CASE("PhysicalCharacter::update, World::step and read_pose allocate nothing, hit or fallen") {
    const bytee::tests::Locomotion locomotion;
    const anim::Skeleton& skeleton = locomotion.skeleton;
    physics::World world = bytee::tests::make_world();
    REQUIRE(bytee::tests::add_ground(world).has_value());
    const math::Transform placement{.translation = {0, 0.4f, 0}};
    anim::Pose animated{skeleton};
    anim::Pose shown{skeleton};
    anim::Result<anim::PhysicalCharacter> character =
        anim::PhysicalCharacter::create(world, skeleton, animated, placement, {.reactions = {.get_up_delay = 0.5f}});
    REQUIRE(character.has_value());
    const anim::JointIndex spine = joint(skeleton, "spine");

    FrameAllocations allocations;
    bool got_up = false;
    const auto frame = [&](int index) {
        locomotion.idle.sample(static_cast<float>(index) * k_frame, animated);
        allocations.ours += allocations_of([&] {
            if (index == 20) {
                character->hit(spine, Vec3{0, 0, -5}); // a stagger
            }
            if (index == 60) {
                character->fall();
            }
            character->update(animated, k_frame);
        });
        allocations.steps += allocations_of([&] { world.step(k_frame); });
        allocations.ours += allocations_of([&] { character->read_pose(shown); });
        got_up = got_up || character->state() == anim::ReactionState::GettingUp;
    };
    frame(0); // warm-up
    allocations = {};
    for (int index = 1; index < 4 * k_frames; ++index) {
        frame(index);
    }
    CHECK(allocations.ours == 0);
    CHECK(allocations.steps == 0);
    CHECK(got_up); // the frames covered a stagger, falling, lying and getting up
}
