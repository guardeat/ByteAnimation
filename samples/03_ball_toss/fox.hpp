#pragma once

// A fox in Ball Toss: it wanders, and runs away from whatever hit it. Its body is physical the whole time, so a ball
// makes it stagger (or, hard enough, fall, lie and get up), and walking into a resting ball trips it a little.

#include "mover.hpp"
#include "physical_body.hpp"
#include "playground.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/samples/species.hpp>

#include <memory>
#include <optional>
#include <random>

namespace bytee::samples {

enum class FoxMood { Looking, Wandering, Fleeing };

class Fox {
private:
    const Species* species_;
    anim::Character animator_;
    std::optional<PhysicalBody> body_;
    std::optional<Mover> mover_; // where its feet may go
    FoxMood mood_ = FoxMood::Looking;
    float mood_time_ = 0.0f; // seconds left in the mood (Looking, Fleeing)
    math::Vec3 position_;    // meters: its feet
    float heading_ = 0.0f;
    math::Vec3 goal_; // where it wanders to, or what it flees from

public:
    // A fox in the playground's world. Nothing when the species has no ragdoll or the world is full.
    [[nodiscard]] static std::unique_ptr<Fox> create(const Species& species, Playground& level, math::Vec3 position,
                                                     float heading);

    Fox(const Species& species, math::Vec3 position, float heading);
    Fox(const Fox&) = delete;
    Fox& operator=(const Fox&) = delete;

    void update(float seconds, const Playground& level, std::mt19937& random); // before the physics step
    void finish() { body_->finish(); }                                         // after it
    // A hit at `joint`: the body reacts (the library), the fox runs from where it came from.
    void hit(anim::JointIndex joint, math::Vec3 impulse);

    [[nodiscard]] const PhysicalBody& body() const noexcept { return *body_; }
    [[nodiscard]] FoxMood mood() const noexcept { return mood_; }

private:
    void set_mood(FoxMood mood, float seconds);
    // Returns whether the fox got most of the way (false: a wall is in the way).
    bool walk(float seconds, float speed);
};

} // namespace bytee::samples
