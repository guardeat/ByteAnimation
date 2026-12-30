#pragma once

// The game's physics world (BytePhysics, on Jolt): the game owns it, with its own collision layers (scenery, balls,
// characters), and steps it at 60 Hz. Characters' bodies live in it; balls are plain bodies, and when one strikes a
// character's body the contact event becomes an impact for the game to turn into a hit.
#include <bytee/math/quat.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/physics/world.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace bytee::samples {

enum class BallKind { Light, Heavy };

// A ball struck a character's body during the last step.
struct BallImpact {
    physics::PartRef part; // the part of the body it struck (the character's articulation and the part in it)
    math::Vec3 point;      // world, meters
    math::Vec3 impulse;    // N·s: the ball's mass times its closing speed, along the direction it came from
    float ball_age = 0.0f; // seconds since the ball was thrown
};

struct BallView {
    math::Transform transform; // world
    BallKind kind = BallKind::Light;
};

// A static box of the level (a wall, a crate, a step, a ramp): balls bounce off it, characters walk around it or up
// it and fall over it.
struct Block {
    math::Vec3 center; // world, meters
    math::Vec3 half_extents;
    math::Quat rotation; // ramps are tilted boxes
};

class Playground {
public:
    static constexpr float k_light_radius = 0.11f; // meters
    static constexpr float k_heavy_radius = 0.24f;

private:
    struct Impl; // the world, its layers, the balls
    std::unique_ptr<Impl> impl_;

public:
    // Builds the world, the ground (top at y = 0) and the level's blocks.
    Playground();
    ~Playground();
    Playground(const Playground&) = delete;
    Playground& operator=(const Playground&) = delete;

    // Where characters live: their ragdolls on character_layer(), the controllers moving them (Mover) on
    // mover_layer(), which touches only the level and other movers. Every character must be destroyed before the
    // playground.
    [[nodiscard]] physics::World& world() noexcept;
    [[nodiscard]] physics::Layer character_layer() const noexcept;
    [[nodiscard]] physics::Layer mover_layer() const noexcept;

    // Adds a ball; the oldest goes when there are too many.
    void throw_ball(BallKind kind, math::Vec3 position, math::Vec3 velocity);
    void step(float seconds);

    [[nodiscard]] std::span<const BallImpact> impacts() const noexcept; // from the last step
    [[nodiscard]] std::span<const Block> blocks() const noexcept;
    // The level's surface under `point` (a raycast down from just above it; balls and characters are not ground).
    [[nodiscard]] std::optional<physics::Hit> ground_below(math::Vec3 point) const noexcept;
    // `point` moved down (or up) onto the ground below it; unchanged where there is none.
    [[nodiscard]] math::Vec3 on_ground(math::Vec3 point) const noexcept;
    void balls(std::vector<BallView>& out) const;
    [[nodiscard]] std::size_t ball_count() const noexcept;
};

} // namespace bytee::samples
