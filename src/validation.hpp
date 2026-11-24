#pragma once

// Private: the data rules for clips and skeletons, in one place. ClipBuilder, Clip::with_annotations and the runtime
// format (archive.cpp, which treats its input as untrusted) all validate through these functions, so a rule and its
// error message exist once.

#include <bytee/anim/clip_annotations.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/key.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

namespace bytee::anim::detail {

[[nodiscard]] bool is_finite(float value) noexcept;
[[nodiscard]] bool is_finite(math::Vec3 v) noexcept;
[[nodiscard]] bool is_finite(math::Quat q) noexcept;

// A finite time in [0, duration]: where keys, contacts and events may lie.
[[nodiscard]] bool is_clip_time(float time, float duration) noexcept;

// A clip duration: finite and not negative.
[[nodiscard]] bool is_valid_duration(float duration) noexcept;

// A rest transform a skeleton can hold: finite, with a non-zero rotation.
[[nodiscard]] bool is_valid_rest(const math::Transform& rest) noexcept;

// What is wrong with `value` as a key of its channel ("is not finite", "is a zero quaternion", "is 1.5, outside
// [0, 1]" for stiffness), or nothing.
[[nodiscard]] std::optional<std::string> invalid_key_value(math::Vec3 value);
[[nodiscard]] std::optional<std::string> invalid_key_value(math::Quat value);
[[nodiscard]] std::optional<std::string> invalid_key_value(float stiffness);

// Checks the track of `channel` ("rotation", ...) for `joint` (its name): at least one key, finite times in increasing
// order within [0, duration], valid values. `key_at(k)` returns key k of `key_count`, so tracks stored as keys
// (ClipBuilder) and as separate time / value arrays (the runtime format) share this check.
template <class Value_, class KeyAt_>
    requires std::is_invocable_r_v<Key<Value_>, KeyAt_&, std::size_t>
[[nodiscard]] Result<void> validate_track(std::string_view channel, std::string_view joint, std::size_t key_count,
                                          KeyAt_&& key_at, float duration) {
    if (key_count == 0) {
        return make_error(ErrorCode::InvalidData, "{} track of joint '{}' has no keys", channel, joint);
    }
    float previous_time = 0.0f;
    for (std::size_t k = 0; k < key_count; ++k) {
        const Key<Value_> key = key_at(k);
        if (!is_finite(key.time) || key.time < 0.0f) {
            return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' has an invalid time {}", channel, k,
                              joint, key.time);
        }
        if (k > 0 && key.time <= previous_time) {
            return make_error(ErrorCode::InvalidData, "{} keys of joint '{}' are not in increasing time order", channel,
                              joint);
        }
        if (key.time > duration) {
            return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' at {}s is after the duration {}s",
                              channel, k, joint, key.time, duration);
        }
        if (const std::optional<std::string> problem = invalid_key_value(key.value)) {
            return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' {}", channel, k, joint, *problem);
        }
        previous_time = key.time;
    }
    return {};
}

// A weight that blends: in [0, 1] (false for NaN).
[[nodiscard]] constexpr bool is_unit_interval(float value) noexcept {
    return value >= 0.0f && value <= 1.0f;
}

// What is wrong with `weights` as a per-joint mask for a skeleton of `joint_count` joints ("has 3 weights, the
// skeleton 4 joints", "weights must be in [0, 1]"), or nothing. MotionBuilder masks and Character layer masks share it.
[[nodiscard]] std::optional<std::string> invalid_mask(std::span<const float> weights, std::size_t joint_count);

// Checks annotations for a clip of `joint_count` joints lasting `duration` seconds (see Clip::with_annotations).
[[nodiscard]] Result<void> validate_annotations(const ClipAnnotations& annotations, std::string_view clip_name,
                                                std::size_t joint_count, float duration);

} // namespace bytee::anim::detail
