#pragma once

// The clip player's recent events (foot contacts, clip events) as lines for the panel, newest last.

#include <bytee/anim/character.hpp>
#include <bytee/anim/skeleton.hpp>

#include <span>
#include <string>
#include <vector>

namespace bytee::samples {

class EventLog {
private:
    std::vector<std::string> lines_;

public:
    // Adds this frame's events, stamped with `seconds` (since the player started), keeping the most recent few.
    void record(std::span<const anim::CharacterEvent> events, const anim::Skeleton& skeleton, float seconds);

    [[nodiscard]] std::span<const std::string> lines() const noexcept { return lines_; }
};

} // namespace bytee::samples
