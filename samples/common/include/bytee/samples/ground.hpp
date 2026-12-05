#pragma once

// The samples' ground: a static, effectively infinite floor in a BytePhysics world, rough as earth (friction 0.8).

#include <bytee/physics/world.hpp>

namespace bytee::samples {

// The ground with its top at `height` (meters). CapacityExceeded in a full world.
inline physics::Result<physics::BodyId> add_ground(physics::World& world, float height = 0.0f) {
    constexpr float k_extent = 2000.0f;
    return world.create_body({.shape = physics::Box{.half_extents = {k_extent, 1.0f, k_extent}},
                              .transform = {.translation = {0.0f, height - 1.0f, 0.0f}},
                              .motion = physics::MotionType::Static,
                              .material = {.friction = 0.8f}});
}

} // namespace bytee::samples
