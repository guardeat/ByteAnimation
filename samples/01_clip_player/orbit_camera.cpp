#include "orbit_camera.hpp"

#include <algorithm>
#include <imgui.h>

namespace bytee::samples {

namespace {

constexpr float k_orbit_sensitivity = 0.006f; // radians per point

} // namespace

void OrbitControls::update(OrbitCamera& camera, const SampleWindow& window, float seconds, float size) {
    const bool dragging = window.is_mouse_button_down(MouseButton::Left);
    if (dragging && (drag_from_ || !ImGui::GetIO().WantCaptureMouse)) {
        const CursorPosition cursor = window.cursor_position();
        if (drag_from_) {
            camera.yaw -= static_cast<float>(cursor.x - drag_from_->x) * k_orbit_sensitivity;
            camera.pitch = std::clamp(camera.pitch + static_cast<float>(cursor.y - drag_from_->y) * k_orbit_sensitivity,
                                      -0.2f, 1.45f);
        }
        drag_from_ = cursor;
    } else {
        drag_from_.reset();
    }
    const float zoom = (window.is_key_down(Key::S) ? 1.0f : 0.0f) - (window.is_key_down(Key::W) ? 1.0f : 0.0f);
    camera.distance = std::clamp(camera.distance * std::exp(zoom * seconds * 1.5f), size * 0.3f, size * 8.0f);
}

} // namespace bytee::samples
