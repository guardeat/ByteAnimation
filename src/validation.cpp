#include "validation.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <initializer_list>
#include <vector>

namespace bytee::anim::detail {

bool is_finite(float value) noexcept {
    return std::isfinite(value);
}

bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool is_finite(math::Quat q) noexcept {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

bool is_clip_time(float time, float duration) noexcept {
    return std::isfinite(time) && time >= 0.0f && time <= duration;
}

bool is_valid_duration(float duration) noexcept {
    return std::isfinite(duration) && duration >= 0.0f;
}

std::optional<std::string> invalid_mask(std::span<const float> weights, std::size_t joint_count) {
    if (weights.size() != joint_count) {
        return std::format("has {} weights, the skeleton {} joints", weights.size(), joint_count);
    }
    if (!std::ranges::all_of(weights, is_unit_interval)) {
        return "weights must be in [0, 1]";
    }
    return std::nullopt;
}

bool is_valid_rest(const math::Transform& rest) noexcept {
    return is_finite(rest.translation) && is_finite(rest.rotation) && is_finite(rest.scale) &&
           math::length_squared(rest.rotation) > 0.0f;
}

std::optional<std::string> invalid_key_value(math::Vec3 value) {
    if (!is_finite(value)) {
        return "is not finite";
    }
    return std::nullopt;
}

std::optional<std::string> invalid_key_value(math::Quat value) {
    if (!is_finite(value)) {
        return "is not finite";
    }
    if (math::length_squared(value) <= 0.0f) {
        return "is a zero quaternion";
    }
    return std::nullopt;
}

std::optional<std::string> invalid_key_value(float stiffness) {
    if (!is_finite(stiffness)) {
        return "is not finite";
    }
    if (stiffness < 0.0f || stiffness > 1.0f) {
        return std::format("is {}, outside [0, 1]", stiffness);
    }
    return std::nullopt;
}

Result<void> validate_annotations(const ClipAnnotations& annotations, std::string_view clip_name,
                                  std::size_t joint_count, float duration) {
    for (const Contact& contact : annotations.contacts) {
        if (contact.joint >= joint_count) {
            return make_error(ErrorCode::InvalidData, "contact for joint {} of a {}-joint clip", contact.joint,
                              joint_count);
        }
        for (const float time : {contact.start, contact.end}) {
            if (!is_clip_time(time, duration)) {
                return make_error(ErrorCode::InvalidData, "contact time {} outside [0, {}]", time, duration);
            }
        }
    }
    const std::vector<float>& markers = annotations.sync_markers;
    for (std::size_t i = 0; i < markers.size(); ++i) {
        const bool in_range = is_finite(markers[i]) && markers[i] >= 0.0f && markers[i] < duration;
        if (!in_range || (i > 0 && markers[i] <= markers[i - 1])) {
            return make_error(ErrorCode::InvalidData,
                              "sync markers must be distinct, sorted and in [0, {}) (marker {} is {})", duration, i,
                              markers[i]);
        }
    }
    for (const ClipEvent& event : annotations.events) {
        if (event.name.empty()) {
            return make_error(ErrorCode::InvalidData, "clip '{}' has an event without a name", clip_name);
        }
        if (!is_clip_time(event.time, duration)) {
            return make_error(ErrorCode::InvalidData, "event '{}' at {}s is outside [0, {}]", event.name, event.time,
                              duration);
        }
    }
    return {};
}

} // namespace bytee::anim::detail
