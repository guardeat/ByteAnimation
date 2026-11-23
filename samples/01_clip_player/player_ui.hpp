#pragma once

// The ImGui panel: model and clip selection, blending, playback, the timeline, view options, events and timings.

#include "options.hpp"
#include "player.hpp"

#include <cstddef>
#include <optional>
#include <span>

namespace bytee::samples {

// Builds the panel for this frame (between ImGui::NewFrame and ImGui::Render), applying edits to `player`; returns
// the index of a model to switch to, if one was picked.
[[nodiscard]] std::optional<std::size_t> build_player_ui(Player& player, std::span<const ModelChoice> models,
                                                         std::size_t current_model);

} // namespace bytee::samples
