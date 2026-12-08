#include "mover.hpp"

#include <bytee/math/scalar.hpp>

#include <utility>

namespace bytee::samples {

std::optional<Mover> Mover::create(Playground& level, math::Vec3 position, float radius, float height) {
    physics::World& world = level.world();
    const physics::Result<physics::CharacterId> id = world.create_character({
        .capsule = {.radius = radius, .half_height = 0.5f * height - radius},
        .position = position,
        .layer = level.mover_layer(),
        .max_slope = math::radians(40.0f),
        .step_height = 0.25f,
    });
    if (!id) {
        return std::nullopt;
    }
    return std::optional<Mover>{std::in_place, world, *id};
}

Mover::Mover(physics::World& world, physics::CharacterId id) noexcept
    : world_(&world)
    , id_(id) {}

Mover::Mover(Mover&& other) noexcept
    : world_(other.world_)
    , id_(std::exchange(other.id_, physics::CharacterId{})) {}

Mover& Mover::operator=(Mover&& other) noexcept {
    if (this != &other) {
        if (id_.is_valid()) {
            world_->destroy_character(id_);
        }
        world_ = other.world_;
        id_ = std::exchange(other.id_, physics::CharacterId{});
    }
    return *this;
}

Mover::~Mover() {
    if (id_.is_valid()) {
        world_->destroy_character(id_);
    }
}

void Mover::move(math::Vec3 velocity, float seconds) noexcept {
    if (seconds > 0.0f) {
        world_->move_character(id_, {velocity.x, 0.0f, velocity.z}, seconds);
    }
}

void Mover::place(math::Vec3 position) noexcept {
    world_->set_character_transform(id_, position, {});
}

} // namespace bytee::samples
