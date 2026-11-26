#pragma once

// The sample's own Jolt world, set up the way a game has it: the game initializes Jolt, owns a PhysicsSystem with its
// own layers (scenery, balls, characters) and steps it. Characters live in it through anim::JoltBackend. Balls are
// plain Jolt bodies; when one strikes a character's body, the impact is collected for the game to turn into a hit.

#include <bytee/anim/physics_backend.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

namespace bytee::samples {

enum class BallKind { Light, Heavy };

// A ball struck a character's body during the last step.
struct BallImpact {
    math::Vec3 point;      // world, meters
    math::Vec3 impulse;    // N·s: the ball's mass times its closing speed, along the direction it came from
    float ball_age = 0.0f; // seconds since the ball was thrown
};

struct BallView {
    math::Mat4 transform; // world
    BallKind kind = BallKind::Light;
};

// A static box of the level (a wall, a crate): balls bounce off it, characters walk around it and fall over it.
struct Block {
    math::Vec3 center; // world, meters
    math::Vec3 half_extents;
};

class Playground {
public:
    static constexpr float k_light_radius = 0.11f; // meters
    static constexpr float k_heavy_radius = 0.24f;

private:
    struct Impl; // Jolt types stay in playground.cpp
    std::unique_ptr<Impl> impl_;

public:
    // Initializes Jolt (one playground per process), builds the system, the ground (top at y = 0) and the level's
    // blocks.
    Playground();
    ~Playground();
    Playground(const Playground&) = delete;
    Playground& operator=(const Playground&) = delete;

    // Where characters live. Every character must be destroyed before the playground.
    [[nodiscard]] anim::PhysicsBackend& backend() noexcept;

    // Adds a ball; the oldest goes when there are too many.
    void throw_ball(BallKind kind, math::Vec3 position, math::Vec3 velocity);
    void step(float seconds);

    [[nodiscard]] std::span<const BallImpact> impacts() const noexcept; // from the last step
    [[nodiscard]] std::span<const Block> blocks() const noexcept;
    // Where a character, a circle of `radius` on the ground, ends up at `position`: pushed out of any block it
    // overlaps, so a move into a wall slides along it. The simplest character controller: the library animates
    // bodies; where a character may go is the game's. (Moves are a few centimeters per frame, thinner than any
    // block, so nothing tunnels through.)
    [[nodiscard]] math::Vec3 keep_clear(math::Vec3 position, float radius) const noexcept;
    void balls(std::vector<BallView>& out) const;
    [[nodiscard]] std::size_t ball_count() const noexcept;
};

} // namespace bytee::samples
