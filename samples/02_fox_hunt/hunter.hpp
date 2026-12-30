#pragma once

// The hunter: walks where the player says, always facing the aim, and holds the gun out along it (two-bone IK on the
// right arm).

#include <bytee/anim/character.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/samples/species.hpp>

#include <optional>
#include <span>
#include <vector>

namespace bytee::samples {

struct HunterInput {
    math::Vec2 move; // x: right, y: forward, each in [-1, 1]
    bool run = false;
};

class Hunter {
private:
    const Species* species_;
    anim::Character animator_;
    std::optional<anim::GoalId> aim_goal_; // the right hand reaching along the aim
    anim::JointIndex hand_ = 0;
    anim::JointIndex shoulder_ = 0;
    float arm_length_ = 0.0f; // model units
    math::Vec3 position_;     // meters, on the ground
    float heading_ = 0.0f;
    math::Vec3 aim_{0.0f, 0.0f, 1.0f};
    std::vector<math::Mat4> model_;  // per skeleton joint, model space
    std::vector<math::Mat4> joints_; // per skin joint, world space
    math::Mat4 placed_;

public:
    static constexpr float k_walk_speed = 1.6f; // m/s
    static constexpr float k_run_speed = 3.6f;  // m/s

    explicit Hunter(const Species& species);
    Hunter(const Hunter&) = delete;
    Hunter& operator=(const Hunter&) = delete;

    // Moves (relative to `heading`, the aim's direction about +Y), animates, and aims along `aim` (unit, world).
    void update(float seconds, const HunterInput& input, float heading, math::Vec3 aim);

    [[nodiscard]] math::Vec3 position() const noexcept { return position_; }
    [[nodiscard]] std::span<const math::Mat4> skin() const noexcept { return joints_; }
    // The gun's transform (a box along +Z around its center), and where bullets leave it.
    [[nodiscard]] math::Transform gun() const noexcept;
    [[nodiscard]] math::Vec3 muzzle() const noexcept;

private:
    [[nodiscard]] math::Vec3 hand() const noexcept;
};

} // namespace bytee::samples
