#pragma once

// A fox: wanders the field, stops to look around, flees from the hunter, and drops as a ragdoll when shot.

#include <bytee/anim/character.hpp>
#include <bytee/anim/jolt_world.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/samples/species.hpp>

#include <optional>
#include <random>
#include <span>
#include <vector>

namespace bytee::samples {

enum class FoxMood { Surveying, Wandering, Fleeing, Dead };

// Where a ray meets a fox: the distance along the ray and the joint whose bone it hit.
struct FoxHit {
    float distance = 0.0f;
    anim::JointIndex joint = 0;
};

class Fox {
private:
    const Species* species_;
    anim::Character animator_;
    std::optional<anim::PhysicalCharacter>
        body_;             // none when the ragdoll could not be created (then shots just remove it)
    math::Vec3 position_;  // meters, on the ground
    float heading_ = 0.0f; // radians about +Y, 0: +Z
    math::Vec3 goal_;      // where a wandering fox walks to
    FoxMood mood_ = FoxMood::Surveying;
    float mood_time_ = 0.0f; // seconds left surveying or fleeing; seconds dead
    anim::Pose pose_;
    std::vector<math::Mat4> model_;  // per skeleton joint, model space
    std::vector<math::Mat4> joints_; // per skin joint, world space (skinning)
    math::Mat4 placed_;              // model space -> world, as last drawn

public:
    static constexpr float k_field_radius = 16.0f; // meters: foxes stay inside this circle

    Fox(const Species& species, anim::PhysicsBackend& world, math::Vec3 position, float heading, std::mt19937& random);
    Fox(const Fox&) = delete;
    Fox& operator=(const Fox&) = delete;

    // Before the physics step: decides where to go, moves, animates and drives the ragdoll.
    void update(float seconds, math::Vec3 hunter, std::mt19937& random);
    // After the physics step: the pose to draw.
    void finish();

    // The nearest bone `direction` (unit) from `origin` passes within reach of, if any.
    [[nodiscard]] std::optional<FoxHit> intersect(math::Vec3 origin, math::Vec3 direction) const noexcept;
    // A bullet: knocks the fox down (it does not get up).
    void shoot(anim::JointIndex joint, math::Vec3 impulse) noexcept;
    // Something scary happened at `from`: run away.
    void startle(math::Vec3 from) noexcept;

    [[nodiscard]] FoxMood mood() const noexcept { return mood_; }
    [[nodiscard]] float seconds_dead() const noexcept { return mood_ == FoxMood::Dead ? mood_time_ : 0.0f; }
    [[nodiscard]] math::Vec3 position() const noexcept { return position_; }
    [[nodiscard]] math::Vec3 center() const noexcept; // the hips, world space (for aiming)
    [[nodiscard]] std::span<const math::Mat4> skin() const noexcept { return joints_; }

private:
    void set_mood(FoxMood mood, float seconds) noexcept;
    void think(float seconds, math::Vec3 hunter, std::mt19937& random) noexcept;
    void walk(float seconds, math::Vec3 toward, float speed, bool away) noexcept;
};

} // namespace bytee::samples
