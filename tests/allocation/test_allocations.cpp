// No heap allocation while evaluating a frame (the core performance rule): characters, program states, goals and the
// pose algebra, counted by the replaced global operator new (counting_allocator.cpp) after a warm-up frame.

#include "allocation/allocation_counter.hpp"
#include "support/joints.hpp"
#include "support/locomotion.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip.hpp>
#include <bytee/anim/goals.hpp>
#include <bytee/anim/inertializer.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <new>
#include <optional>
#include <variant>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::allocations_of;
using bytee::tests::joint;
using math::Vec3;

namespace {

// MSVC's debug library allocates a checker for every vector that is moved (the inertializer swaps poses) where the same
// code allocates nothing in release: where poses are swapped, its numbers say nothing about ours.
#if defined(_ITERATOR_DEBUG_LEVEL) && _ITERATOR_DEBUG_LEVEL > 0
constexpr bool k_checked_iterators = true;
#else
constexpr bool k_checked_iterators = false;
#endif

constexpr float k_frame = 1.0f / 60.0f;
constexpr int k_frames = 240; // 4 s: every clip loops, every event and contact is crossed

// "speed" sweeps from idle through walk to run over the frames, so the blend space visits all its samples.
float speed_at(int frame) {
    return 4.5f * static_cast<float>(frame) / static_cast<float>(k_frames);
}

} // namespace

TEST_CASE("The counting allocator sees every kind of new") {
    struct alignas(64) Wide {
        float values[16];
    };
    // The objects escape through `keep`: an optimizer may remove a new / delete pair whose memory is never observed,
    // which would hide the replacement instead of testing it.
    std::vector<const void*> keep;
    keep.reserve(8);
    std::unique_ptr<int> single;
    std::unique_ptr<int[]> array;
    std::unique_ptr<Wide> wide;
    std::unique_ptr<int> nothrow;
    std::vector<float> grown;
    const std::size_t count = allocations_of([&] {
        single = std::make_unique<int>(1);
        array = std::make_unique<int[]>(3);
        wide = std::make_unique<Wide>();
        nothrow.reset(new (std::nothrow) int{2});
        grown.reserve(100);
    });
    keep.insert(keep.end(), {single.get(), array.get(), wide.get(), nothrow.get(), grown.data()});
    CHECK(count == 5);
    CHECK(std::ranges::none_of(keep, [](const void* pointer) { return pointer == nullptr; }));
}

TEST_CASE("Character::update allocates nothing: blend space, masked blend, layer, root motion, events, goals, fades") {
    const bytee::tests::Locomotion locomotion;
    anim::Character character{locomotion.skeleton, {.root_motion_joint = "hips"}};
    locomotion.set_up(character);
    character.update(k_frame); // warm-up

    std::size_t events = 0;
    float travelled = 0.0f;
    const std::size_t allocations = allocations_of([&] {
        for (int frame = 0; frame < k_frames; ++frame) {
            character.set("speed", speed_at(frame));
            character.set("wave", 0.5f + 0.5f * std::sin(0.1f * static_cast<float>(frame)));
            character.update(k_frame);
            events += character.events().size();
            travelled += character.root_motion().translation.z;
        }
    });
    CHECK((k_checked_iterators || allocations == 0));
    CHECK(events > 0);       // the frames crossed clip events and contacts
    CHECK(travelled > 1.0f); // and moved the character by root motion
    CHECK(character.pose().joint_count() == locomotion.skeleton.joint_count());

    // A switch (play() may allocate) fades out with the inertializer while updating, still without allocating.
    REQUIRE(character.play(locomotion.walk).has_value());
    bool faded = false;
    const std::size_t fading_allocations = allocations_of([&] {
        for (int frame = 0; frame < 60; ++frame) {
            character.update(k_frame);
            faded = faded || character.is_fading();
        }
    });
    CHECK((k_checked_iterators || fading_allocations == 0));
    CHECK(faded);
}

TEST_CASE("ProgramState allocates nothing: update, evaluate, clip weights, joint deltas, blend space weights") {
    const bytee::tests::Locomotion locomotion;
    const anim::JointIndex hips = joint(locomotion.skeleton, "hips");
    anim::ProgramState state{locomotion.program};
    anim::Pose pose{locomotion.skeleton};
    std::vector<float> clip_weights(locomotion.program.clip_count());
    std::array<float, anim::k_max_blend_samples> sample_weights{};
    const anim::ParamId speed = *locomotion.program.find_param("speed");

    const auto frame = [&](int index) {
        state.set(speed, speed_at(index));
        state.update(k_frame);
        state.evaluate(pose);
        state.clip_weights(clip_weights);
        state.blend_space_weights(0, sample_weights);
        return state.joint_delta(hips).translation.z;
    };
    frame(0); // warm-up

    float travelled = 0.0f;
    bool found = false;
    const std::size_t allocations = allocations_of([&] {
        for (int index = 0; index < k_frames; ++index) {
            travelled += frame(index);
        }
        found = state.set("wave", 1.0f); // a lookup by name
    });
    CHECK(allocations == 0);
    CHECK(found);
    CHECK(travelled > 1.0f);
}

TEST_CASE("Goals::apply allocates nothing: two-bone, look-at and foot placement") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Goals goals{skeleton};
    const anim::GoalId reach = goals.add(*anim::two_bone_goal(skeleton, "left_foot"));
    const anim::GoalId look = goals.add(*anim::look_at_goal(skeleton, "head"));
    // Captureless: the std::function stores it inline, and calling it allocates nothing.
    const anim::GoalId feet = goals.add(*anim::foot_placement_goal(
        skeleton, "hips", {"left_foot", "right_foot"}, [](Vec3 position) -> std::optional<anim::GroundHit> {
            return anim::GroundHit{.height = 0.1f * std::sin(3.0f * position.x + position.z),
                                   .normal = math::normalize(Vec3{0.1f, 1, 0})};
        }));
    anim::Pose pose{skeleton};

    const auto frame = [&](int index) {
        const float t = static_cast<float>(index) * k_frame;
        pose.reset_to_rest(skeleton);
        goals.two_bone(reach).target = Vec3{0.1f, 0.3f + 0.1f * std::sin(t), 0.2f};
        goals.look_at(look).target = Vec3{std::cos(t), 1.6f, 2};
        goals.foot_placement(feet).weight = 0.5f + 0.5f * std::sin(t);
        goals.apply(pose, k_frame);
    };
    frame(0); // warm-up

    const std::size_t allocations = allocations_of([&] {
        for (int index = 1; index < k_frames; ++index) {
            frame(index);
        }
    });
    CHECK(allocations == 0);
    CHECK(goals.model().size() == skeleton.joint_count());
}

TEST_CASE("The pose algebra allocates nothing: sampling, blending, adding, local to model, inertializing") {
    const bytee::tests::Locomotion locomotion;
    const anim::Skeleton& skeleton = locomotion.skeleton;
    anim::Pose walk{skeleton};
    anim::Pose run{skeleton};
    anim::Pose blended{skeleton};
    std::vector<float> mask(skeleton.joint_count(), 0.5f);
    std::vector<math::Transform> model(skeleton.joint_count());
    std::vector<math::Mat4> matrices(skeleton.joint_count());
    anim::Inertializer inertia{skeleton};
    const anim::Pose rest{skeleton};

    const auto frame = [&](int index) {
        const float t = static_cast<float>(index) * k_frame;
        locomotion.walk.sample(t, walk);
        locomotion.run.sample(t, run, anim::Wrap::Clamp);
        blend_poses(walk, run, 0.3f, {}, blended);
        blend_poses(blended, run, 0.6f, mask, blended);
        add_pose_delta(blended, run, rest, 0.5f, mask, blended);
        blended.set_local(0, locomotion.walk.sample_joint(0, t));
        if (index % 60 == 0) {
            inertia.transition(blended);
        }
        inertia.update(blended, k_frame);
        anim::to_model(skeleton, blended, model);
        anim::to_model_matrices(skeleton, blended, matrices);
    };
    frame(0); // warm-up

    const std::size_t allocations = allocations_of([&] {
        for (int index = 1; index < k_frames; ++index) {
            frame(index);
        }
    });
    CHECK((k_checked_iterators || allocations == 0));
}
