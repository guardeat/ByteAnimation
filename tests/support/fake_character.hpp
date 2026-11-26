#pragma once

// A PhysicalCharacter on a FakeBackend: the small humanoid (meters) standing in its rest pose, fixed frames of 1/8 s.

#include "support/fake_backend.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <optional>
#include <utility>
#include <vector>

namespace bytee::tests {

// One frame: 1/8 s. With option times and stiffness that are binary fractions too, every product and difference the
// reaction logic computes is exact, so checks compare stiffness exactly.
inline constexpr float k_fake_frame = 0.125f;

// The number of whole fake frames in `seconds`.
[[nodiscard]] inline int fake_frames_in(float seconds) {
    return static_cast<int>(std::lround(seconds / k_fake_frame));
}

struct FakeScene {
    anim::Skeleton skeleton;
    FakeBackend backend;
    anim::Pose animated{skeleton}; // the animation every frame: the rest pose until the test changes it
    std::optional<anim::PhysicalCharacter> character;

    // In humanoid(), every joint has a body and body i is joint i, so joints index the recorded bodies directly.
    explicit FakeScene(const anim::ReactionOptions& options = {}, const math::Transform& placement = {},
                       anim::Skeleton body = humanoid())
        : skeleton(std::move(body)) {
        anim::Result<anim::PhysicalCharacter> created =
            anim::PhysicalCharacter::create(backend, skeleton, animated, placement, {.reactions = options});
        REQUIRE(created.has_value());
        character.emplace(*std::move(created));
    }

    // The character's backend ragdoll (the scene's only one).
    [[nodiscard]] FakeBackend::Ragdoll& ragdoll() { return backend.ragdoll(); }
    // The last drive: one entry per body.
    [[nodiscard]] const std::vector<anim::BodyDrive>& drive() { return ragdoll().drive; }

    // Runs `count` frames of the animation (the world does not step: the fake's state is what the test scripts).
    void run_frames(int count) {
        for (int frame = 0; frame < count; ++frame) {
            character->update(animated, k_fake_frame);
        }
    }
    // Knocks the character down; the bodies come to rest moved rigidly by `motion` and it lies after settling.
    void lie(const math::Transform& motion, float settle_time) {
        character->fall();
        backend.move_rigidly(motion);
        ragdoll().max_speed = 0.0f;
        run_frames(fake_frames_in(settle_time));
        REQUIRE(character->state() == anim::ReactionState::Lying);
    }
};

} // namespace bytee::tests
