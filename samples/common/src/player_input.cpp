#include <bytee/samples/player_input.hpp>

namespace bytee::samples {

namespace {

using platform::Key;
using platform::MouseButton;

constexpr float k_mouse_turn = 0.0025f; // radians per point

float axis(const platform::Keyboard& keyboard, Key positive, Key negative) {
    return (keyboard.down(positive) ? 1.0f : 0.0f) - (keyboard.down(negative) ? 1.0f : 0.0f);
}

} // namespace

PlayerInput read_player_input(platform::Window& window, const platform::Input& input) {
    const platform::Keyboard& keyboard = input.keyboard;
    const platform::Mouse& mouse = input.mouse;
    if (keyboard.pressed(Key::Escape)) {
        window.set_cursor_captured(false);
    }
    if (!window.is_cursor_captured()) {
        if (mouse.pressed(MouseButton::Left)) {
            window.set_cursor_captured(true);
        }
        return {};
    }
    return {.move = {axis(keyboard, Key::D, Key::A), axis(keyboard, Key::W, Key::S)},
            .run = keyboard.down(Key::LeftShift),
            .turn = mouse.motion() * k_mouse_turn,
            .primary = mouse.down(MouseButton::Left),
            .primary_pressed = mouse.pressed(MouseButton::Left),
            .secondary_pressed = mouse.pressed(MouseButton::Right),
            .action_pressed = keyboard.pressed(Key::E)};
}

} // namespace bytee::samples
