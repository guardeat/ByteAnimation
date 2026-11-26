#include "event_log.hpp"

#include <cstddef>
#include <format>
#include <variant>

namespace bytee::samples {

namespace {

constexpr std::size_t k_size = 6;

} // namespace

void EventLog::record(std::span<const anim::CharacterEvent> events, const anim::Skeleton& skeleton, float seconds) {
    for (const anim::CharacterEvent& event : events) {
        if (const auto* landed = std::get_if<anim::ContactBegan>(&event.what)) {
            lines_.push_back(std::format("{:7.2f} s  {} lands", seconds, skeleton.name(landed->joint)));
        } else if (const auto* crossed = std::get_if<anim::ClipEventCrossed>(&event.what)) {
            lines_.push_back(std::format("{:7.2f} s  event '{}'", seconds, crossed->name));
        }
    }
    if (lines_.size() > k_size) {
        lines_.erase(lines_.begin(), lines_.end() - k_size);
    }
}

} // namespace bytee::samples
