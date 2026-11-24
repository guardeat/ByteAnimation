#pragma once

// Private: SlotRange, a contiguous run of clip slots (for ProgramState::clip_weights).

#include <cstdint>

namespace bytee::anim::detail {

// Clip slots follow the order the program samples them, so every motion inside a program covers a contiguous
// range of slots: [first, end).
struct SlotRange {
    std::uint32_t first = 0;
    std::uint32_t end = 0;
};

} // namespace bytee::anim::detail
