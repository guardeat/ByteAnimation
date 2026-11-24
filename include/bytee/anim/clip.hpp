#pragma once

// Clip: immutable keyframe animation for one skeleton, shared by every character that plays it.
//
//   anim::ClipBuilder builder{skeleton, "wave"};
//   builder.rotation("right_arm", keys).stiffness("right_arm", {{0.0f, 1.0f}, {0.5f, 0.3f}});
//   anim::Result<anim::Clip> clip = builder.build();
//   clip->sample(time, pose);                      // writes every joint of `pose`
//
// Every joint has four channels: translation, rotation, scale and stiffness. A channel without keys holds the
// skeleton's rest value (stiffness: k_default_stiffness), so sampling always produces a complete pose. Besides its
// keys a clip carries annotations (clip_annotations.hpp): contacts, sync markers (which define its phase) and events.

#include <bytee/anim/clip_annotations.hpp>
#include <bytee/anim/config.hpp>
#include <bytee/anim/detail/clip_channels.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/key.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

enum class Wrap : std::uint8_t {
    Loop,  // time wraps into [0, duration)
    Clamp, // time clamps to [0, duration]
};

class Clip {
private:
    std::string name_;
    float duration_ = 0.0f;
    std::uint64_t skeleton_fingerprint_ = 0;
    detail::ClipChannels channels_;
    ClipAnnotations annotations_;

public:
    // An empty clip (no joints); real ones come from ClipBuilder::build() or load_clip().
    Clip() = default;

    [[nodiscard]] std::string_view name() const noexcept { return name_; }
    [[nodiscard]] float duration() const noexcept { return duration_; }
    // Skeleton::fingerprint() of the skeleton the clip was built for.
    [[nodiscard]] std::uint64_t skeleton_fingerprint() const noexcept { return skeleton_fingerprint_; }
    [[nodiscard]] std::size_t joint_count() const noexcept { return channels_.rotations.interpolation.size(); }
    // Whether the clip was built for `skeleton` (the one rule every API that takes a clip and a skeleton checks).
    [[nodiscard]] bool is_for(const Skeleton& skeleton) const noexcept {
        return skeleton_fingerprint_ == skeleton.fingerprint() && joint_count() == skeleton.joint_count();
    }
    // Keys over all joints and channels, including the single keys of rest-value channels.
    [[nodiscard]] std::size_t key_count() const noexcept {
        return channels_.translations.times.size() + channels_.rotations.times.size() + channels_.scales.times.size() +
               channels_.stiffness.times.size();
    }

    // `time` mapped into the clip by `wrap`. Loop maps any time (also negative) into [0, duration); a clip of
    // duration 0 always maps to 0.
    [[nodiscard]] float wrap_time(float time, Wrap wrap) const noexcept;

    // Writes the clip's pose at `time` into every joint of `pose` (same joint count; asserted). Between the last key
    // and the duration a channel holds its last value. No allocation.
    void sample(float time, Pose& pose, Wrap wrap = Wrap::Loop) const noexcept;

    // One joint's local transform at `time` (what sample() writes for it). No allocation.
    [[nodiscard]] math::Transform sample_joint(JointIndex joint, float time, Wrap wrap = Wrap::Loop) const noexcept;

    [[nodiscard]] const ClipAnnotations& annotations() const noexcept { return annotations_; }
    // Contacts, sorted by joint, then start. See detect_contacts / annotate_contacts (contacts.hpp).
    [[nodiscard]] std::span<const Contact> contacts() const noexcept { return annotations_.contacts; }
    // The times where a cycle segment begins (e.g. each time the leading foot lands): sorted, in [0, duration).
    [[nodiscard]] std::span<const float> sync_markers() const noexcept { return annotations_.sync_markers; }
    // Named events, sorted by time.
    [[nodiscard]] std::span<const ClipEvent> events() const noexcept { return annotations_.events; }

    // True when `joint` is in contact at `time` (wrapped into the clip by looping).
    [[nodiscard]] bool in_contact(JointIndex joint, float time) const noexcept;

    // A copy with these annotations (replacing all), sorted. ErrorCode::InvalidData for contacts of joints outside the
    // clip, contact or event times outside [0, duration] (or not finite), events without a name, or sync markers that
    // are not distinct, sorted and in [0, duration).
    [[nodiscard]] Result<Clip> with_annotations(ClipAnnotations annotations) const;
    // A copy with these contacts and sync markers, keeping the events (see with_annotations).
    [[nodiscard]] Result<Clip> with_contacts(std::vector<Contact> contacts, std::vector<float> sync_markers) const;
    // A copy with these events, keeping the contacts and sync markers (see with_annotations).
    [[nodiscard]] Result<Clip> with_events(std::vector<ClipEvent> events) const;

    // Phase: which cycle segment and how far into it. With k sync markers the phase is in [0, k): segment i runs from
    // marker i to marker i + 1 (the last one wraps to the first marker of the next loop). Without markers the phase is
    // the normalized time in [0, 1). Looping is assumed.
    [[nodiscard]] std::size_t phase_segments() const noexcept {
        return std::max<std::size_t>(annotations_.sync_markers.size(), 1);
    }
    [[nodiscard]] float phase_at(float time) const noexcept;
    // The time in [0, duration) of `phase` (any value; wrapped into [0, phase_segments())).
    [[nodiscard]] float time_at_phase(float phase) const noexcept;
    // Seconds the segment containing `phase` lasts (the duration without markers).
    [[nodiscard]] float segment_duration(float phase) const noexcept;

private:
    // Validates, sorts and stores `annotations`.
    [[nodiscard]] Result<void> set_annotations(ClipAnnotations annotations);

    // The builder and the runtime format create clips from their parts.
    friend class ClipBuilder;
    friend std::vector<std::byte> save(const Clip& clip);
    friend Result<Clip> load_clip(std::span<const std::byte> bytes, const Skeleton& skeleton);
};

} // namespace bytee::anim
