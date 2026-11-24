#pragma once

// An over-the-shoulder camera: it orbits a point above and to the right of the hunter, looking along the aim.

#include <bytee/math/mat.hpp>
#include <bytee/math/projection.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/vec.hpp>

#include <algorithm>
#include <cmath>

namespace bytee::samples {

struct FollowCamera {
    float yaw = 0.0f;    // radians about +Y; 0 looks along +Z
    float pitch = 0.12f; // radians below the horizon (negative: above)
    float distance = 3.0f;
    math::Vec3 eye;
    math::Vec3 direction{0.0f, 0.0f, 1.0f}; // unit, where the crosshair points

    // Turns by a mouse movement (radians) and follows the hunter standing at `hunter`.
    void update(math::Vec2 turn, math::Vec3 hunter) noexcept {
        yaw = math::wrap_angle(yaw - turn.x);
        pitch = std::clamp(pitch + turn.y, -0.6f, 0.9f);
        direction = {std::sin(yaw) * std::cos(pitch), -std::sin(pitch), std::cos(yaw) * std::cos(pitch)};
        const math::Vec3 flat_forward{std::sin(yaw), 0.0f, std::cos(yaw)};
        const math::Vec3 right = math::cross(flat_forward, math::axis::y);
        const math::Vec3 pivot = hunter + math::Vec3{0.0f, 1.6f, 0.0f} + right * 0.8f;
        eye = pivot - direction * distance;
        eye.y = std::max(eye.y, 0.25f); // never below the ground
    }

    [[nodiscard]] math::Mat4 view() const noexcept { return math::look_at(eye, eye + direction); }
    [[nodiscard]] math::Mat4 view_projection(float aspect) const noexcept {
        return math::perspective_reverse_z(0.9f, aspect, 0.05f) * view();
    }
};

} // namespace bytee::samples
