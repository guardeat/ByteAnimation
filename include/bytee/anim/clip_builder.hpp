#pragma once

// ClipBuilder: collects keyframe tracks by joint name and validates them into a Clip.
//
//   anim::ClipBuilder builder{skeleton, "wave"};
//   builder.rotation("right_arm", rotation_keys)                      // any contiguous range of keys
//       .stiffness("right_arm", {{0.0f, 1.0f}, {0.5f, 0.3f}})         // or a braced list
//       .event("wave_peak", 0.4f);
//   anim::Result<anim::Clip> clip = builder.build();

#include <bytee/anim/clip.hpp>
#include <bytee/anim/clip_annotations.hpp>
#include <bytee/anim/detail/clip_channels.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/key.hpp>
#include <bytee/anim/skeleton.hpp>

#include <concepts>
#include <cstddef>
#include <initializer_list>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

// A read-only view of keys that binds to braced lists as well as to vectors, arrays and spans (std::span accepts
// braced lists only from C++26). A parameter type: it does not own the keys, so never store one.
template <class Value_>
class KeySpan {
private:
    std::span<const Key<Value_>> keys_;

public:
    constexpr KeySpan() noexcept = default;
    constexpr KeySpan(std::initializer_list<Key<Value_>> keys) noexcept
        : keys_(keys.begin(), keys.size()) {}
    template <std::ranges::contiguous_range Range_>
        requires std::ranges::sized_range<Range_> && std::same_as<std::ranges::range_value_t<Range_>, Key<Value_>>
    constexpr KeySpan(const Range_& keys) noexcept
        : keys_(std::ranges::data(keys), std::ranges::size(keys)) {}

    [[nodiscard]] constexpr std::span<const Key<Value_>> keys() const noexcept { return keys_; }
};

// Builds clips for one skeleton, which must outlive the builder (not the clip).
class ClipBuilder {
private:
    const Skeleton* skeleton_;
    std::string name_;
    std::optional<float> duration_; // empty: the time of the last key
    detail::ClipTracks tracks_;
    std::vector<ClipEvent> events_;

public:
    explicit ClipBuilder(const Skeleton& skeleton, std::string name = {});

    // The clip's length in seconds (>= every key time). Default: the time of the last key over all tracks.
    ClipBuilder& duration(float seconds);

    // A named event at `time` seconds (within the duration).
    ClipBuilder& event(std::string name, float time);

    // One track per joint and channel: `builder.stiffness("arm", {{0.0f, 1.0f}, {1.0f, 0.2f}})`.
    ClipBuilder& translation(std::string_view joint, KeySpan<math::Vec3> keys,
                             Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& rotation(std::string_view joint, KeySpan<math::Quat> keys,
                          Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& scale(std::string_view joint, KeySpan<math::Vec3> keys,
                       Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& stiffness(std::string_view joint, KeySpan<float> keys,
                           Interpolation interpolation = Interpolation::Linear);

    // ErrorCode::InvalidData for: unknown joints, two tracks for the same joint and channel, tracks without keys,
    // negative or non-increasing key times, keys after the duration, non-finite values, zero-length rotations,
    // stiffness outside [0, 1], invalid events (see Clip::with_annotations). ErrorCode::InvalidArgument for a negative
    // or non-finite duration. Rotations are normalized.
    [[nodiscard]] Result<Clip> build() const;
};

} // namespace bytee::anim
