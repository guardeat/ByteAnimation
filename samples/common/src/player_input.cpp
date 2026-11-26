#include <bytee/samples/player_input.hpp>

#include <imgui.h>

namespace bytee::samples {

namespace {

constexpr float k_mouse_turn = 0.0025f; // radians per screen point

float axis(const SampleWindow& window, Key positive, Key negative) {
    return (window.is_key_down(positive) ? 1.0f : 0.0f) - (window.is_key_down(negative) ? 1.0f : 0.0f);
}

} // namespace

PlayerInput PlayerInputReader::read(const SampleWindow& window) {
    const bool primary = window.is_mouse_button_down(MouseButton::Left);
    const bool secondary = window.is_mouse_button_down(MouseButton::Right);
    const bool action = window.is_key_down(Key::E);
    const bool primary_pressed = primary && !primary_was_down_;
    const bool secondary_pressed = secondary && !secondary_was_down_;
    const bool action_pressed = action && !action_was_down_;
    primary_was_down_ = primary;
    secondary_was_down_ = secondary;
    action_was_down_ = action;

    PlayerInput input;
    if (window.is_key_down(Key::Escape)) {
        window.set_cursor_captured(false);
    }
    if (!window.is_cursor_captured()) {
        last_cursor_.reset();
        if (primary_pressed && !ImGui::GetIO().WantCaptureMouse) {
            window.set_cursor_captured(true);
        }
        return input;
    }
    const CursorPosition cursor = window.cursor_position();
    if (last_cursor_) {
        input.turn =
            math::Vec2{static_cast<float>(cursor.x - last_cursor_->x), static_cast<float>(cursor.y - last_cursor_->y)} *
            k_mouse_turn;
    }
    last_cursor_ = cursor;
    input.move = {axis(window, Key::D, Key::A), axis(window, Key::W, Key::S)};
    input.run = window.is_key_down(Key::LeftShift);
    input.primary = primary;
    input.primary_pressed = primary_pressed;
    input.secondary_pressed = secondary_pressed;
    input.action_pressed = action_pressed;
    return input;
}

} // namespace bytee::samples
