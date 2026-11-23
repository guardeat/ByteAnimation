#pragma once

// The weights a blend space gives its samples for the current parameter values.

#include "program_data.hpp"

#include <span>

namespace bytee::anim::detail {

// Gradient band interpolation of `space` at the point of its parameters in `params`, into `weights` (one per sample;
// sum 1). No allocation.
void blend_space_weights(const BlendSpace& space, std::span<const float> params, std::span<float> weights) noexcept;

} // namespace bytee::anim::detail
