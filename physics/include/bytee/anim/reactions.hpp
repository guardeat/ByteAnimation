#pragma once

// Reactions: a character that takes hits, falls, lies and gets up, from a powered ragdoll.
//
//   anim::Reactions reactions{*world.create_ragdoll(skeleton, desc, placement, pose), skeleton, placement};
//   reactions.hit(chest, {0.0f, 0.0f, -20.0f});        // a stagger; a hard enough hit knocks the character down
//   // every frame:
//   reactions.drive(character.pose(), dt);             // the animation this frame
//   world.step(dt);
//   reactions.read_pose(pose);                         // what to draw, at reactions.placement()
//
// Animated: the motors hold the animation (the root too) and the output shows each joint between the simulation and
// the animation by its stiffness, so a hit's stiffness dip shows as a stagger. Falling: the root is released and the
// joints keep only some muscle tone. Lying: the body has come to rest; facing() picks a get-up clip. GettingUp: the
// placement moves under the body and the lying pose blends into the animation.

#include <bytee/anim/pose.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace bytee::anim {

enum class ReactionState { Animated, Falling, Lying, GettingUp };

// Which way a lying character faces: up (on its back) or down (on its front).
enum class Facing { Up, Down };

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
    math::Vec3 forward{0.0f, 0.0f, 1.0f};     // the character's forward in model space (for facing())
};

class Reactions {
private:
    Ragdoll ragdoll_;
    const Skeleton* skeleton_;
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
    // Takes over `ragdoll` (made for `skeleton`, which outlives this) for a character drawn at `placement` (meters,
    // as for the ragdoll).
    Reactions(Ragdoll ragdoll, const Skeleton& skeleton, const math::Transform& placement,
              const ReactionOptions& options = {});

    // A hit at the joint's part (an impulse in N·s, world space): pushes it and dips stiffness around it, or knocks
    // the character down when hard enough. Falling or lying characters are only pushed; while getting up, a hit hard
    // enough knocks the character back down and a lighter one is absorbed.
    void hit(JointIndex joint, math::Vec3 impulse) noexcept;
    // Knocks the character down (from Animated or GettingUp; ignored while falling or lying).
    void fall() noexcept;
    // Starts getting up; false unless lying.
    bool get_up() noexcept;

    // Before PhysicsWorld::step: advances the state by `seconds` and drives the ragdoll toward `animated` (the
    // animation this frame, placed at placement()). No allocation.
    void drive(const Pose& animated, float seconds) noexcept;
    // After PhysicsWorld::step: the pose to draw at placement() (joints without a part keep the animation). No
    // allocation.
    void read_pose(Pose& out) const noexcept;

    [[nodiscard]] ReactionState state() const noexcept { return state_; }
    // Which way the character lies (Lying and GettingUp).
    [[nodiscard]] Facing facing() const noexcept { return facing_; }
    // The factor hits apply to the animation's stiffness at `joint` (1: untouched).
    [[nodiscard]] float hit_stiffness(JointIndex joint) const noexcept;
    [[nodiscard]] const math::Transform& placement() const noexcept { return placement_; }
    // Moves the character (Animated only; the root's motors pull it to the new place).
    void set_placement(const math::Transform& placement) noexcept;
    [[nodiscard]] Ragdoll& ragdoll() noexcept { return ragdoll_; }
    [[nodiscard]] const Ragdoll& ragdoll() const noexcept { return ragdoll_; }

private:
    [[nodiscard]] std::size_t distance(JointIndex a, JointIndex b) const noexcept;
    void update_falling(float seconds) noexcept;
    void lie_down() noexcept;
};

} // namespace bytee::anim
