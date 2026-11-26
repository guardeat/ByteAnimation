#pragma once

// What the player of a third-person sample does this frame, read from the mouse and keyboard. Clicking captures the
// mouse (that click does nothing else); Escape frees it, so the HUD can be used.

#include "sample_window.hpp"

#include <bytee/math/vec.hpp>

#include <optional>

namespace bytee::samples {

struct PlayerInput {
    math::Vec2 move;                // WASD: x right, y forward, each in [-1, 1]
    bool run = false;               // Shift
    math::Vec2 turn;                // the mouse: radians this frame (x: right, y: down)
    bool primary = false;           // the left button is down
    bool primary_pressed = false;   // ...went down this frame
    bool secondary_pressed = false; // the right button went down this frame
    bool action_pressed = false;    // E went down this frame
};

class PlayerInputReader {
private:
    std::optional<CursorPosition> last_cursor_;
    bool primary_was_down_ = false;
    bool secondary_was_down_ = false;
    bool action_was_down_ = false;

public:
    [[nodiscard]] PlayerInput read(const SampleWindow& window);
};

} // namespace bytee::samples
