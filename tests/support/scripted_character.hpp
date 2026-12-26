#pragma once

// A PhysicalCharacter in a BytePhysics scripted world (bytee::physics_scripted: nothing is simulated, so every part is
// where the test puts it): the small humanoid (meters) standing in its rest pose, fixed frames of 1/8 s. Scripts move
// the parts as the motors would, or rigidly, and set their speed and sleep.

#include "support/skeletons.hpp"

#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/physics/scripted.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace bytee::tests {

// One frame: 1/8 s. With option times and stiffness that are binary fractions too, every product and difference the
// reaction logic computes is exact, so checks compare stiffness exactly.
inline constexpr float k_scripted_frame = 0.125f;

// The number of whole scripted frames in `seconds`.
[[nodiscard]] inline int scripted_frames_in(float seconds) {
    return static_cast<int>(std::lround(seconds / k_scripted_frame));
}

struct ScriptedScene {
    anim::Skeleton skeleton;
    physics::World world = *physics::World::create();
    anim::Pose animated{skeleton}; // the animation every frame: the rest pose until the test changes it
    std::optional<anim::PhysicalCharacter> character;
    anim::RagdollDesc desc;             // the body it was built from (parents of parts)
    std::vector<math::Transform> built; // every part's world transform at creation

    // In humanoid(), every joint has a part and part i is joint i, so joints index the parts directly.
    explicit ScriptedScene(const anim::ReactionOptions& options = {}, const math::Transform& placement = {},
                           anim::Skeleton body = humanoid())
        : skeleton(std::move(body))
        , desc(*anim::make_ragdoll_desc(skeleton)) {
        anim::Result<anim::PhysicalCharacter> created =
            anim::PhysicalCharacter::create(world, skeleton, animated, placement, {.reactions = options});
        REQUIRE(created.has_value());
        character.emplace(*std::move(created));
        built = transforms();
    }

    [[nodiscard]] physics::ArticulationId articulation() const { return character->articulation(); }
    [[nodiscard]] std::uint32_t parts() const { return world.part_count(articulation()); }
    [[nodiscard]] physics::BodyId part_body(std::size_t part) const {
        return world.part_body(articulation(), static_cast<std::uint32_t>(part));
    }
    // The last drive: one entry per part (zero strength everywhere before the first).
    [[nodiscard]] std::span<const physics::PartDrive> drive() const {
        return physics::scripted::last_drive(world, articulation());
    }
    [[nodiscard]] std::uint32_t drive_count() const { return physics::scripted::drive_count(world, articulation()); }
    [[nodiscard]] std::uint32_t teleport_count() const {
        return physics::scripted::teleport_count(world, articulation());
    }
    // Every part's world transform now.
    [[nodiscard]] std::vector<math::Transform> transforms() const {
        std::vector<math::Transform> out(parts());
        world.read(articulation(), out);
        return out;
    }
    // A part's linear velocity: the scripted world applies impulses exactly (Δv = impulse / mass).
    [[nodiscard]] math::Vec3 velocity(std::size_t part) const { return world.linear_velocity(part_body(part)); }

    // Runs `count` frames of the animation (the world does not step: the parts are where the test scripts them).
    void run_frames(int count) {
        for (int frame = 0; frame < count; ++frame) {
            character->update(animated, k_scripted_frame);
        }
    }

    // Script: every part where the last drive pulls it — the root at its target, every other part at its target
    // rotation relative to its parent, keeping its offset from the parent as built (bones are rigid).
    void follow_drive() {
        const std::span<const physics::PartDrive> drives = drive();
        std::vector<math::Transform> now(parts());
        for (std::size_t i = 0; i < now.size(); ++i) {
            const std::optional<std::size_t> parent = desc.parts[i].parent;
            if (!parent) {
                now[i] = drives[i].target;
                continue;
            }
            const math::Vec3 offset = (math::inverse(built[*parent]) * built[i]).translation;
            now[i] = now[*parent] * math::Transform{.translation = offset, .rotation = drives[i].target.rotation};
        }
        place(now);
    }
    // Script: the whole body as built, moved rigidly by `motion` (world space), at rest.
    void move_rigidly(const math::Transform& motion) {
        std::vector<math::Transform> now(parts());
        for (std::size_t i = 0; i < now.size(); ++i) {
            now[i] = motion * built[i];
        }
        place(now);
    }
    // Script: the fastest part's speed (m/s; the others at rest).
    void set_max_speed(float speed) {
        for (std::uint32_t i = 0; i < parts(); ++i) {
            world.set_linear_velocity(part_body(i), {});
        }
        world.set_linear_velocity(part_body(0), {speed, 0.0f, 0.0f});
    }
    // Script: whether the body sleeps.
    void set_asleep(bool asleep) {
        for (std::uint32_t i = 0; i < parts(); ++i) {
            physics::scripted::set_asleep(world, part_body(i), asleep);
        }
    }

    // Knocks the character down; the parts come to rest moved rigidly by `motion` and it lies after settling.
    void lie(const math::Transform& motion, float settle_time) {
        character->fall();
        move_rigidly(motion);
        run_frames(scripted_frames_in(settle_time));
        REQUIRE(character->state() == anim::ReactionState::Lying);
    }

private:
    // Places the parts without counting as the character's teleport (set_transform per part, velocities zeroed).
    void place(std::span<const math::Transform> transforms) {
        for (std::uint32_t i = 0; i < transforms.size(); ++i) {
            world.set_transform(part_body(i), transforms[i]);
            world.set_linear_velocity(part_body(i), {});
            world.set_angular_velocity(part_body(i), {});
        }
    }
};

} // namespace bytee::tests
