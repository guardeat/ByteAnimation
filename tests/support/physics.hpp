#pragma once

// Physics test fixtures: fixed frames, BytePhysics worlds on Jolt (these tests link bytee::physics_jolt), the ground,
// and a physical humanoid standing on it.

#include "support/joints.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <concepts>
#include <optional>
#include <utility>

namespace bytee::tests {

// One frame at 60 Hz: every frame steps the world once.
inline constexpr float k_frame = 1.0f / 60.0f;

// A world (gravity -Y by default).
[[nodiscard]] inline physics::World make_world(math::Vec3 gravity = {0.0f, -9.81f, 0.0f},
                                               const physics::WorldCapacity& capacity = {}) {
    return *physics::World::create({.gravity = gravity, .capacity = capacity});
}

// A static box of scenery, as rough as ground (friction 0.8). CapacityExceeded in a full world.
inline physics::Result<physics::BodyId> add_box(physics::World& world, const math::Transform& placement,
                                                math::Vec3 half_extents) {
    return world.create_body({.shape = physics::Box{.half_extents = half_extents},
                              .transform = placement,
                              .motion = physics::MotionType::Static,
                              .material = {.friction = 0.8f}});
}

// A static, effectively infinite floor whose top is at `height` (meters).
inline physics::Result<physics::BodyId> add_ground(physics::World& world, float height = 0.0f) {
    constexpr float k_extent = 2000.0f;
    return add_box(world, {.translation = {0.0f, height - 1.0f, 0.0f}}, {k_extent, 1.0f, k_extent});
}

// The number of whole frames in `seconds` (loops count frames: no accumulated `t += dt` drift).
[[nodiscard]] inline int frames_in(float seconds) {
    return static_cast<int>(std::lround(seconds / k_frame));
}

// Steps `world` for `seconds`, one frame at a time.
inline void step_for(physics::World& world, float seconds) {
    for (int frame = 0, frames = frames_in(seconds); frame < frames; ++frame) {
        world.step(k_frame);
    }
}

// The simulated position of `joint` in world meters (the ragdoll read at `placement`, its scale applied).
[[nodiscard]] inline math::Vec3 joint_in_world(const anim::Skeleton& skeleton, const anim::detail::Ragdoll& ragdoll,
                                               const math::Transform& placement, anim::JointIndex joint) {
    anim::Pose pose{skeleton};
    ragdoll.read_pose(pose, placement);
    return math::transform_point(placement, model_of(skeleton, pose)[joint].translation * ragdoll.meters_per_unit());
}

// A physical humanoid (meters) held just above the ground (its foot capsules clear it) at `placement`.
struct ReactionScene {
    anim::Skeleton skeleton = humanoid();
    physics::World world = make_world();
    anim::Pose animated{skeleton}; // the rest pose: standing, arms out
    std::optional<anim::PhysicalCharacter> character;

    explicit ReactionScene(const anim::ReactionOptions& options = {},
                           const math::Transform& placement = {.translation = {0, 0.4f, 0}}) {
        REQUIRE(add_ground(world).has_value());
        anim::Result<anim::PhysicalCharacter> created =
            anim::PhysicalCharacter::create(world, skeleton, animated, placement, {.reactions = options});
        REQUIRE(created.has_value());
        character.emplace(*std::move(created));
    }

    // Runs frames until `done` or `seconds` pass; returns whether `done` happened.
    template <class Done_>
        requires std::predicate<Done_>
    bool run(float seconds, Done_ done) {
        for (int frame = 0, frames = frames_in(seconds); frame < frames; ++frame) {
            character->update(animated, k_frame);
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
    // Runs until the character is in `state`, at most `seconds`; returns whether it got there.
    bool run_until(anim::ReactionState state, float seconds) {
        return run(seconds, [&] { return character->state() == state; });
    }
    [[nodiscard]] anim::Pose pose() const {
        anim::Pose out{skeleton};
        character->read_pose(out);
        return out;
    }
    // Where `joint` is shown, in world meters (the humanoid is in meters).
    [[nodiscard]] math::Vec3 joint_in_world(anim::JointIndex joint) const {
        return math::transform_point(character->placement(), model_of(skeleton, pose())[joint].translation);
    }
};

} // namespace bytee::tests
