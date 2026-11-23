#pragma once

// Headless rendering for automated visual checks: one frame of a player, offscreen, written as a PPM image.

#include "player.hpp"

#include <bytee/core/log.hpp>

#include <string>

namespace bytee::samples {

// Renders `player` at 1280x800 to `output`; returns the process exit code (errors are logged).
[[nodiscard]] int render_screenshot(const Player& player, const std::string& output, core::Logger& logger);

} // namespace bytee::samples
