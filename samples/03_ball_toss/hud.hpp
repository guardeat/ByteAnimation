#pragma once

// Ball Toss's HUD: the crosshair, the throw's charge, the score, and toggles to compare what each part of the
// character control does (usable with the mouse freed: Escape).

#include "game.hpp"

namespace bytee::samples {

void build_hud(const GameStats& stats, ThrowerOptions& options, float charge, bool mouse_captured);

} // namespace bytee::samples
