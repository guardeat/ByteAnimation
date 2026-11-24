#pragma once

// Private: wrapping a looping quantity (clip time, phase, cycle) into its period.

#include <cmath>

namespace bytee::anim::detail {

// `value` in [0, period) (`period` > 0): negative values wrap from the end. Adding the period to a tiny negative
// remainder can round up to the period itself; that becomes 0, so the result is always below the period.
[[nodiscard]] inline float wrap(float value, float period) noexcept {
    float wrapped = std::fmod(value, period);
    if (wrapped < 0.0f) {
        wrapped += period;
    }
    return wrapped < period ? wrapped : 0.0f;
}

} // namespace bytee::anim::detail
