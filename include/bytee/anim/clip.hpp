#pragma once

// Clip: immutable keyframe animation for one skeleton, shared by every character that plays it.
//
//   anim::ClipBuilder builder{skeleton, "wave"};
//   builder.rotation("right_arm", keys).stiffness("right_arm", {{0.0f, 1.0f}, {0.5f, 0.3f}});
//   anim::Result<anim::Clip> clip = builder.build();
//   clip->sample(time, pose);                      // writes every joint of `pose`
//
// Every joint has four channels: translation, rotation, scale and stiffness. A channel without keys holds the
// skeleton's rest value (stiffness: k_default_stiffness), so sampling always produces a complete pose.

#include <bytee/anim/config.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

template <class Value_>
struct Key {
    float time = 0.0f; // seconds
    Value_ value{};
};

using TranslationKey = Key<math::Vec3>;
using RotationKey = Key<math::Quat>;
using ScaleKey = Key<math::Vec3>;
using StiffnessKey = Key<float>;

enum class Interpolation : std::uint8_t {
    Linear, // lerp; rotations nlerp along the shortest path
    Step,   // the previous key's value until the next key
};

enum class Wrap : std::uint8_t {
    Loop,  // time wraps into [0, duration)
    Clamp, // time clamps to [0, duration]
};

namespace detail {

struct ClipAccess; // archive.cpp: reads and writes a clip's channels

// One channel type for every joint: joint j's keys are [offsets[j], offsets[j + 1]) in times / values.
template <class Value_>
struct Channel {
    std::vector<std::uint32_t> offsets;
    std::vector<float> times;
    std::vector<Value_> values;
    std::vector<Interpolation> interpolation; // per joint
};

} // namespace detail

class Clip {
private:
    std::string name_;
    float duration_ = 0.0f;
    std::uint64_t skeleton_fingerprint_ = 0;
    detail::Channel<math::Vec3> translations_;
    detail::Channel<math::Quat> rotations_;
    detail::Channel<math::Vec3> scales_;
    detail::Channel<float> stiffness_;

public:
    // An empty clip (no joints); real ones come from ClipBuilder::build().
    Clip() = default;

    [[nodiscard]] std::string_view name() const noexcept { return name_; }
    [[nodiscard]] float duration() const noexcept { return duration_; }
    // Skeleton::fingerprint() of the skeleton the clip was built for.
    [[nodiscard]] std::uint64_t skeleton_fingerprint() const noexcept { return skeleton_fingerprint_; }
    [[nodiscard]] std::size_t joint_count() const noexcept { return rotations_.interpolation.size(); }
    // Keys over all joints and channels, including the single keys of rest-value channels.
    [[nodiscard]] std::size_t key_count() const noexcept {
        return translations_.times.size() + rotations_.times.size() + scales_.times.size() + stiffness_.times.size();
    }

    // `time` mapped into the clip by `wrap`. Loop maps any time (also negative) into [0, duration); a clip of
    // duration 0 always maps to 0.
    [[nodiscard]] float wrap_time(float time, Wrap wrap) const noexcept;

    // Writes the clip's pose at `time` into every joint of `pose` (same joint count; asserted). Between the last key
    // and the duration a channel holds its last value. No allocation.
    void sample(float time, Pose& pose, Wrap wrap = Wrap::Loop) const noexcept;

private:
    friend class ClipBuilder;
    friend struct detail::ClipAccess;
};

// Collects keyframe tracks by joint name and validates them into a Clip for one skeleton. The skeleton must outlive
// the builder (not the clip).
class ClipBuilder {
private:
    template <class Value_>
    struct Track {
        std::string joint;
        std::vector<Key<Value_>> keys;
        Interpolation interpolation = Interpolation::Linear;
    };

    const Skeleton* skeleton_;
    std::string name_;
    std::optional<float> duration_; // empty: the time of the last key
    std::vector<Track<math::Vec3>> translations_;
    std::vector<Track<math::Quat>> rotations_;
    std::vector<Track<math::Vec3>> scales_;
    std::vector<Track<float>> stiffness_;

public:
    explicit ClipBuilder(const Skeleton& skeleton, std::string name = {});

    // The clip's length in seconds (>= every key time). Default: the time of the last key over all tracks.
    ClipBuilder& duration(float seconds);

    ClipBuilder& translation(std::string_view joint, std::span<const TranslationKey> keys,
                             Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& rotation(std::string_view joint, std::span<const RotationKey> keys,
                          Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& scale(std::string_view joint, std::span<const ScaleKey> keys,
                       Interpolation interpolation = Interpolation::Linear);
    ClipBuilder& stiffness(std::string_view joint, std::span<const StiffnessKey> keys,
                           Interpolation interpolation = Interpolation::Linear);

    // Braced lists: `builder.stiffness("arm", {{0.0f, 1.0f}, {1.0f, 0.2f}})`.
    ClipBuilder& translation(std::string_view joint, std::initializer_list<TranslationKey> keys,
                             Interpolation interpolation = Interpolation::Linear) {
        return translation(joint, std::span{keys.begin(), keys.size()}, interpolation);
    }
    ClipBuilder& rotation(std::string_view joint, std::initializer_list<RotationKey> keys,
                          Interpolation interpolation = Interpolation::Linear) {
        return rotation(joint, std::span{keys.begin(), keys.size()}, interpolation);
    }
    ClipBuilder& scale(std::string_view joint, std::initializer_list<ScaleKey> keys,
                       Interpolation interpolation = Interpolation::Linear) {
        return scale(joint, std::span{keys.begin(), keys.size()}, interpolation);
    }
    ClipBuilder& stiffness(std::string_view joint, std::initializer_list<StiffnessKey> keys,
                           Interpolation interpolation = Interpolation::Linear) {
        return stiffness(joint, std::span{keys.begin(), keys.size()}, interpolation);
    }

    // ErrorCode::InvalidData for: unknown joints, two tracks for the same joint and channel, tracks without keys,
    // negative or non-increasing key times, keys after the duration, non-finite values, zero-length rotations,
    // stiffness outside [0, 1]. ErrorCode::InvalidArgument for a negative or non-finite duration. Rotations are
    // normalized.
    [[nodiscard]] Result<Clip> build() const;

private:
    // One channel for every joint: the tracks' keys, and a single key holding `rest[j]` for joints without a track.
    template <class Value_>
    [[nodiscard]] Result<detail::Channel<Value_>> build_channel(std::string_view channel,
                                                                const std::vector<Track<Value_>>& tracks,
                                                                std::span<const Value_> rest, float duration) const;
};

} // namespace bytee::anim
