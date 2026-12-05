#pragma once

// A character's body in Ball Toss: an anim::PhysicalCharacter (its powered ragdoll and its reactions) plus what is
// drawn from it. The animation drives it; the physics step moves it; what it does after a hit (stagger, fall, lie, get
// up) is the library's.

#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/physics/world.hpp>
#include <bytee/samples/species.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace bytee::samples {

class PhysicalBody {
private:
    const Species* species_;
    anim::PhysicalCharacter character_;
    anim::Pose pose_;               // what is drawn: the simulated body
    std::vector<math::Mat4> model_; // per skeleton joint, model space
    std::vector<math::Mat4> skin_;  // per skin joint, world space
    math::Mat4 placed_;             // model space -> world

public:
    // A body in `world` on `layer`, standing in `pose` at `position` (on the ground) facing `heading`. Nothing when
    // the species has no ragdoll or the world is full.
    [[nodiscard]] static std::optional<PhysicalBody> create(const Species& species, physics::World& world,
                                                            physics::Layer layer, const anim::Pose& pose,
                                                            math::Vec3 position, float heading,
                                                            const anim::ReactionOptions& reactions);

    PhysicalBody(const Species& species, anim::PhysicalCharacter character, const anim::Pose& pose);

    // Before the physics step: drive the ragdoll toward `animated`, standing at `position` facing `heading` (ignored
    // while the body is down: then the physics owns where it is).
    void drive(const anim::Pose& animated, math::Vec3 position, float heading, float seconds);
    // After the step: read the simulated pose and update what is drawn.
    void finish();

    void hit(anim::JointIndex joint, math::Vec3 impulse) { character_.hit(joint, impulse); }
    // The body in the world, and the joint a part of it follows (contact events name parts).
    [[nodiscard]] physics::ArticulationId articulation() const noexcept { return character_.articulation(); }
    [[nodiscard]] anim::JointIndex part_joint(std::uint32_t part) const noexcept { return character_.part_joint(part); }

    [[nodiscard]] anim::ReactionState state() const noexcept { return character_.state(); }
    [[nodiscard]] bool is_up() const noexcept { return state() == anim::ReactionState::Animated; }
    // Where the body is now, on the ground, and the way it faces (after getting up: where it landed).
    [[nodiscard]] math::Vec3 position() const noexcept;
    [[nodiscard]] float heading() const noexcept;
    [[nodiscard]] math::Vec3 joint_position(anim::JointIndex joint) const noexcept; // world
    [[nodiscard]] std::span<const math::Mat4> skin() const noexcept { return skin_; }
};

} // namespace bytee::samples
