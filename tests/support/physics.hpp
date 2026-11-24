#pragma once

// Physics test fixtures: fixed frames, a physical humanoid standing on the ground in a Jolt world.

#include "support/joints.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/jolt_world.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <concepts>
#include <optional>
#include <utility>

namespace bytee::tests {

// One frame at 60 Hz: the physics world's default time step, so every step() runs exactly one simulation step.
inline constexpr float k_frame = 1.0f / 60.0f;

// The number of whole frames in `seconds` (loops count frames: no accumulated `t += dt` drift).
[[nodiscard]] inline int frames_in(float seconds) {
    return static_cast<int>(std::lround(seconds / k_frame));
}

// Steps `world` for `seconds`, one frame at a time.
inline void step_for(anim::JoltWorld& world, float seconds) {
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
    anim::JoltWorld world;
    anim::Pose animated{skeleton}; // the rest pose: standing, arms out
    std::optional<anim::PhysicalCharacter> character;

    explicit ReactionScene(const anim::ReactionOptions& options = {},
                           const math::Transform& placement = {.translation = {0, 0.4f, 0}}) {
        REQUIRE(world.add_ground(0.0f).has_value());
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
