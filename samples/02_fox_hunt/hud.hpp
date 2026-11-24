#pragma once

// The heads-up display: crosshair, score and controls (Dear ImGui).

#include "game.hpp"

namespace bytee::samples {

void build_hud(const GameStats& stats, bool mouse_captured);

} // namespace bytee::samples
