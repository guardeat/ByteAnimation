#pragma once

// A camera orbiting the character, and its mouse / keyboard controls.

#include <bytee/math/mat.hpp>
#include <bytee/math/projection.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/platform/input.hpp>

#include <cmath>

namespace bytee::samples {

namespace math = bytee::math;

// Orbits a target point: yaw around +Y, pitch above the ground, distance.
struct OrbitCamera {
    math::Vec3 target;
    float distance = 3.0f;
    float yaw = 0.6f;
    float pitch = 0.25f;

    // Frames a model of height `size` centered on `center`, from the current direction.
    void frame(math::Vec3 center, float size) noexcept {
        target = center;
        distance = size * 2.2f;
    }

    [[nodiscard]] math::Vec3 position() const noexcept {
        return target +
               math::Vec3{std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch)} * distance;
    }
    [[nodiscard]] math::Mat4 view() const noexcept { return math::look_at(position(), target); }
};

// Drag with the left mouse button to orbit, W / S to zoom; the zoom keeps the distance between 0.3 and 8 times `size`
// (the model's). `input` is without what the UI takes, so a drag that starts over the UI belongs to the UI.
void control(OrbitCamera& camera, const platform::Input& input, float seconds, float size);

} // namespace bytee::samples
