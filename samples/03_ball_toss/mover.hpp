#pragma once

// Where a character's feet go: a BytePhysics character controller (an upright capsule) in the playground's world, on
// its movers layer — so it slides along walls, climbs steps and ramps and falls off ledges, while the character's own
// ragdoll (which it never touches) shows the body. Destroyed with its owner.

#include "playground.hpp"

#include <bytee/math/vec.hpp>
#include <bytee/physics/world.hpp>

#include <optional>

namespace bytee::samples {

class Mover {
private:
    physics::World* world_;
    physics::CharacterId id_; // invalid once moved from

public:
    // A capsule `height` tall with `radius`, standing at `position` (its feet). Nothing when the world is full.
    [[nodiscard]] static std::optional<Mover> create(Playground& level, math::Vec3 position, float radius,
                                                     float height);

    Mover(physics::World& world, physics::CharacterId id) noexcept;
    Mover(Mover&& other) noexcept;
    Mover& operator=(Mover&& other) noexcept;
    Mover(const Mover&) = delete;
    Mover& operator=(const Mover&) = delete;
    ~Mover();

    // Moves at the horizontal `velocity` (m/s) for `seconds`, as far as the level lets it; gravity pulls it.
    void move(math::Vec3 velocity, float seconds) noexcept;
    // Puts the feet at `position`, stopped.
    void place(math::Vec3 position) noexcept;

    [[nodiscard]] math::Vec3 position() const noexcept { return world_->character(id_).position; }
    [[nodiscard]] math::Vec3 velocity() const noexcept { return world_->character(id_).velocity; }
};

} // namespace bytee::samples
