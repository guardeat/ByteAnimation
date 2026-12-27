#include "orbit_camera.hpp"

#include <algorithm>

namespace bytee::samples {

namespace {

using platform::Key;

constexpr float k_orbit_sensitivity = 0.006f; // radians per point

} // namespace

void control(OrbitCamera& camera, const platform::Input& input, float seconds, float size) {
    if (input.mouse.down(platform::MouseButton::Left)) {
        const math::Vec2 drag = input.mouse.motion() * k_orbit_sensitivity;
        camera.yaw -= drag.x;
        camera.pitch = std::clamp(camera.pitch + drag.y, -0.2f, 1.45f);
    }
    const float zoom = (input.keyboard.down(Key::S) ? 1.0f : 0.0f) - (input.keyboard.down(Key::W) ? 1.0f : 0.0f);
    camera.distance = std::clamp(camera.distance * std::exp(zoom * seconds * 1.5f), size * 0.3f, size * 8.0f);
}

} // namespace bytee::samples
