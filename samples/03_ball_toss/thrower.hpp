#pragma once

// The thrower: a character whose upper body works independently of its legs.
//   Legs:       the walk clip, facing where the character goes. Backing away from the aim walks backward; standing
//               still, the feet only turn once the torso has twisted too far.
//   Upper body: a masked layer holds the arms still (no walk swing), look-at goals on the spine, chest and head turn
//               the torso to the aim, and two-bone IK on the right arm winds up and throws.
//   Body:       a PhysicalCharacter: balls knock it about too, and loose arms (low stiffness) swing physically.

#include "mover.hpp"
#include "physical_body.hpp"
#include "playground.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/goals.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/samples/species.hpp>

#include <memory>
#include <optional>
#include <vector>

namespace bytee::samples {

struct ThrowerInput {
    math::Vec2 move; // x: right, y: forward (relative to the camera), each in [-1, 1]
    bool run = false;
    bool charge = false; // held: wind up; released: throw a light ball
    bool heavy = false;  // throw a heavy ball now
};

// What the HUD toggles, to compare.
struct ThrowerOptions {
    bool upper_body_layer = true; // the arms keep still while walking (off: they swing with the walk clip)
    bool torso_follows_aim = true;
    bool loose_arms = false; // arm stiffness near zero: the ragdoll's arms dangle and swing
};

struct BallThrow {
    BallKind kind = BallKind::Light;
    math::Vec3 position;
    math::Vec3 velocity;
};

class Thrower {
public:
    static constexpr float k_walk_speed = 1.6f; // m/s, the walk clip at its own pace
    static constexpr float k_run_speed = 3.4f;

private:
    struct Joints {
        anim::JointIndex spine = 0;
        anim::JointIndex hand = 0;
        anim::JointIndex shoulder = 0;
        float arm_length = 0.0f; // model units
    };
    struct Goals {
        std::optional<anim::GoalId> spine;
        std::optional<anim::GoalId> chest;
        std::optional<anim::GoalId> head;
        std::optional<anim::GoalId> hand;
        std::optional<anim::GoalId> feet; // foot placement on the level (steps, ramps)
    };

    const Species* species_;
    anim::Character animator_;
    std::unique_ptr<anim::Program> arms_still_; // the upper body's layer: the walk clip held at its first frame
    std::optional<anim::LayerId> upper_layer_;
    std::vector<float> arm_joints_; // per joint: 1 for the arms (what loose_arms relaxes)
    Joints joints_;
    Goals goals_;
    const Playground* level_; // the ground under the feet (foot placement)
    std::optional<PhysicalBody> body_;
    std::optional<Mover> mover_; // where the feet may go
    anim::Pose animated_;        // the animation this frame, before the body
    math::Vec3 position_;        // meters: the feet
    math::Vec3 velocity_;
    float legs_heading_ = 0.0f; // radians about +Y
    bool turning_ = false;      // standing still, the feet are catching up with the torso
    math::Vec3 aim_{0.0f, 0.0f, 1.0f};
    float charge_ = 0.0f;                // 0..1 while winding up
    std::optional<float> since_release_; // seconds since the last throw, while the arm follows through

public:
    // A thrower in the playground's world (which outlives it). Nothing when the species has no ragdoll or the world
    // is full.
    [[nodiscard]] static std::unique_ptr<Thrower> create(const Species& species, Playground& level,
                                                         math::Vec3 position);

    Thrower(const Species& species, const Playground& level, math::Vec3 position);
    Thrower(const Thrower&) = delete;
    Thrower& operator=(const Thrower&) = delete;

    // Before the physics step: moves, animates and drives the body. Returns a ball to throw, if one leaves the hand.
    [[nodiscard]] std::optional<BallThrow> update(float seconds, const ThrowerInput& input, float camera_yaw,
                                                  math::Vec3 aim, const ThrowerOptions& options);
    void finish() { body_->finish(); } // after the step

    [[nodiscard]] PhysicalBody& body() noexcept { return *body_; }
    [[nodiscard]] const PhysicalBody& body() const noexcept { return *body_; }
    [[nodiscard]] math::Vec3 position() const noexcept { return position_; }
    [[nodiscard]] float charge() const noexcept { return charge_; }
    // Where a light ball would leave the hand, and with what velocity, at the current charge.
    [[nodiscard]] BallThrow aimed_throw(BallKind kind) const noexcept;

private:
    void move(float seconds, const ThrowerInput& input, float camera_yaw);
    // The level's ground under a point in model space (foot placement's question), in model space.
    [[nodiscard]] std::optional<anim::GroundHit> ground_in_model(math::Vec3 model_point) const;
    void aim_upper_body(const ThrowerOptions& options);
    [[nodiscard]] std::optional<BallThrow> throw_arm(float seconds, const ThrowerInput& input);
    [[nodiscard]] math::Transform placement() const noexcept;
};

} // namespace bytee::samples
