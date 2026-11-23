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
#include <bytee/math/transform.hpp>
#include <bytee/math/vec.hpp>

#include <algorithm>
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

// A joint touching the ground (or anything solid) from `start` to `end` seconds. In looping clips a contact may wrap
// around the end: `start > end` means [start, duration) and [0, end].
struct Contact {
    JointIndex joint = 0;
    float start = 0.0f;
    float end = 0.0f;

    friend bool operator==(const Contact&, const Contact&) = default;
};

// A named moment in a clip (a footstep sound, a hit frame, ...); reported by Character when playback crosses it.
struct ClipEvent {
    std::string name;
    float time = 0.0f;

    friend bool operator==(const ClipEvent&, const ClipEvent&) = default;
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
    std::vector<Contact> contacts_;   // sorted by joint, then start
    std::vector<float> sync_markers_; // sorted, distinct, in [0, duration)
    std::vector<ClipEvent> events_;   // sorted by time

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

    // One joint's local transform at `time` (what sample() writes for it). No allocation.
    [[nodiscard]] math::Transform sample_joint(JointIndex joint, float time, Wrap wrap = Wrap::Loop) const noexcept;

    // Named events, sorted by time.
    [[nodiscard]] std::span<const ClipEvent> events() const noexcept { return events_; }
    // A copy with these events (replacing any). ErrorCode::InvalidData for empty names or times outside
    // [0, duration].
    [[nodiscard]] Result<Clip> with_events(std::vector<ClipEvent> events) const;

    // Contacts (sorted by joint, then start) and sync markers: the times where a cycle segment begins, e.g. each
    // time the leading foot lands. See detect_contacts / annotate_contacts (contacts.hpp).
    [[nodiscard]] std::span<const Contact> contacts() const noexcept { return contacts_; }
    [[nodiscard]] std::span<const float> sync_markers() const noexcept { return sync_markers_; }
    // True when `joint` is in contact at `time` (wrapped into the clip by looping).
    [[nodiscard]] bool in_contact(JointIndex joint, float time) const noexcept;

    // A copy with these contacts and sync markers (replacing any). ErrorCode::InvalidData for joints outside the clip,
    // times outside [0, duration], non-finite times, or markers that are not distinct, sorted and in [0, duration).
    [[nodiscard]] Result<Clip> with_contacts(std::vector<Contact> contacts, std::vector<float> sync_markers) const;

    // Phase: which cycle segment and how far into it. With k sync markers the phase is in [0, k): segment i runs from
    // marker i to marker i + 1 (the last one wraps to the first marker of the next loop). Without markers the phase is
    // the normalized time in [0, 1). Looping is assumed.
    [[nodiscard]] std::size_t phase_segments() const noexcept { return std::max<std::size_t>(sync_markers_.size(), 1); }
    [[nodiscard]] float phase_at(float time) const noexcept;
    // The time in [0, duration) of `phase` (any value; wrapped into [0, phase_segments())).
    [[nodiscard]] float time_at_phase(float phase) const noexcept;
    // Seconds the segment containing `phase` lasts (the duration without markers).
    [[nodiscard]] float segment_duration(float phase) const noexcept;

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
    std::vector<ClipEvent> events_;

public:
    explicit ClipBuilder(const Skeleton& skeleton, std::string name = {});

    // The clip's length in seconds (>= every key time). Default: the time of the last key over all tracks.
    ClipBuilder& duration(float seconds);

    // A named event at `time` seconds (within the duration).
    ClipBuilder& event(std::string name, float time);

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
