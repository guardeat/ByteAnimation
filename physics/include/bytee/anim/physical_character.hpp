#pragma once

// PhysicalCharacter: a character with a body — it holds its animation with muscles (stiffness), staggers when hit,
// falls when hit hard, lies, and gets up. Its body is an articulation in a BytePhysics world (bytee::physics), whatever
// engine the program links behind it.
//
//   physics::World world = *physics::World::create();
//   auto hero = anim::PhysicalCharacter::create(world, skeleton, character.pose(), placement,
//                                               {.body = {.meters_per_unit = 0.01f, .total_mass = 80.0f}});
//   hero->hit(chest, {0.0f, 0.0f, -20.0f});       // a stagger; a hard enough hit knocks the character down
//   // every frame:
//   hero->update(character.pose(), dt);           // the animation this frame
//   world.step(dt);
//   hero->read_pose(pose);                        // what to draw, at hero->placement()
//
// Animated: the motors hold the animation (the root too) and the output shows each joint between the simulation and
// the animation by its stiffness, so a hit's stiffness dip shows as a stagger. Falling: the root is released and the
// joints keep only some muscle tone. Lying: the body has come to rest and relaxes; facing() picks a get-up clip.
// GettingUp: the placement moves under the body and the lying pose blends into the animation.

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/physics/world.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace bytee::anim {

enum class ReactionState { Animated, Falling, Lying, GettingUp };

// Which way a lying character faces: up (on its back) or down (on its front).
enum class Facing { Up, Down };

// How a physical character reacts (its body's forward comes from the ragdoll description).
struct ReactionOptions {
    float hit_stiffness = 0.1f; // the hit joint's stiffness right after a hit (scales the animation's)
    float hit_spread = 0.6f;    // the stiffness dip shrinks by this factor per joint away from the hit joint
    float recovery_time = 0.6f; // seconds from a hit back to full stiffness
    // A hit that changes the whole body's velocity by this much (|impulse| / mass, m/s) knocks the character down.
    float knock_down_speed = 1.0f;
    float fall_stiffness = 0.15f; // the most stiffness any joint keeps while falling (muscle tone); lying relaxes
    float settle_speed = 0.25f;   // m/s: the body has come to rest when its fastest part stays slower than this...
    float settle_time = 0.4f;     // ...for this many seconds
    std::optional<float> get_up_delay = 1.0f; // seconds lying before getting up by itself; none: wait for get_up()
    float get_up_time = 0.8f;                 // seconds blending from the lying pose to the animation
};

struct PhysicalCharacterOptions {
    RagdollOptions body;       // how the body is built: scale, mass, limits, the character's forward
    ReactionOptions reactions; // how it reacts
    physics::Layer layer;      // the world's collision layer of the body's parts
};

class PhysicalCharacter {
private:
    detail::Ragdoll ragdoll_;
    ReactionOptions options_;
    math::Transform placement_;
    ReactionState state_ = ReactionState::Animated;
    float state_time_ = 0.0f;   // seconds in the current state
    float settled_time_ = 0.0f; // seconds the body has been slow while falling
    Facing facing_ = Facing::Up;
    math::Transform fall_root_;      // the root part's joint in model space when the fall began (the animated pose)
    std::vector<float> dips_;        // per joint: the stiffness hits took away, in [0, 1], recovering
    std::vector<std::size_t> depth_; // per joint: its number of ancestors (distances along the skeleton)
    Pose target_;                    // what the ragdoll is driven toward (or placed at, getting up)
    Pose lying_;                     // the pose getting up starts from

public:
    // A character for `skeleton` (which outlives it) in `world` (likewise), its body built from the skeleton
    // (make_ragdoll_desc with options.body) and standing in `pose` at `placement` (meters).
    // ErrorCode::InvalidData for a skeleton without a pelvis or long enough bones; CapacityExceeded for a full world.
    [[nodiscard]] static Result<PhysicalCharacter> create(physics::World& world, const Skeleton& skeleton,
                                                          const Pose& pose, const math::Transform& placement,
                                                          const PhysicalCharacterOptions& options = {});
    // The same with a ragdoll description of your own (generated, then edited; validated).
    [[nodiscard]] static Result<PhysicalCharacter>
    create(physics::World& world, const Skeleton& skeleton, const RagdollDesc& body, const Pose& pose,
           const math::Transform& placement, const ReactionOptions& options = {}, physics::Layer layer = {});

    // A hit at the joint's part (an impulse in N·s, world space): pushes it and dips stiffness around it, or knocks
    // the character down when hard enough. Falling or lying characters are only pushed; while getting up, a hit hard
    // enough knocks the character back down and a lighter one is absorbed.
    void hit(JointIndex joint, math::Vec3 impulse) noexcept;
    // Knocks the character down (from Animated or GettingUp; ignored while falling or lying).
    void fall() noexcept;
    // Starts getting up; false unless lying.
    bool get_up() noexcept;

    // Before the world steps: advances the state by `seconds` and drives the body toward `animated` (the animation
    // this frame, placed at placement()). No allocation.
    void update(const Pose& animated, float seconds) noexcept;
    // After the world stepped: the pose to draw at placement() (joints without a part keep the animation). No
    // allocation.
    void read_pose(Pose& out) const noexcept;

    [[nodiscard]] ReactionState state() const noexcept { return state_; }
    // Which way the character lies (Lying and GettingUp).
    [[nodiscard]] Facing facing() const noexcept { return facing_; }
    // The factor hits apply to the animation's stiffness at `joint` now (1: untouched).
    [[nodiscard]] float hit_factor(JointIndex joint) const noexcept;
    [[nodiscard]] const math::Transform& placement() const noexcept { return placement_; }
    // Moves the character (Animated only; the root's motors pull it to the new place).
    void set_placement(const math::Transform& placement) noexcept;
    // The body's mass (kg): an impulse of mass × speed changes its velocity by that speed.
    [[nodiscard]] float mass() const noexcept { return ragdoll_.mass(); }
    // Whether the physics engine stopped simulating the body because it came to rest.
    [[nodiscard]] bool is_asleep() const noexcept { return ragdoll_.is_asleep(); }
    // The body in the world: contact events name its parts (physics::PartRef), queries can ignore it.
    [[nodiscard]] physics::ArticulationId articulation() const noexcept { return ragdoll_.articulation(); }
    // The joint whose bone a part of the body follows (part 0 is the pelvis).
    [[nodiscard]] JointIndex part_joint(std::uint32_t part) const noexcept { return ragdoll_.part_joint(part); }

private:
    PhysicalCharacter(detail::Ragdoll ragdoll, const math::Transform& placement, const ReactionOptions& options);
    [[nodiscard]] const Skeleton& skeleton() const noexcept { return ragdoll_.skeleton(); }
    [[nodiscard]] std::size_t distance(JointIndex a, JointIndex b) const noexcept;
    void update_falling(float seconds) noexcept;
    void lie_down() noexcept;
};

} // namespace bytee::anim
