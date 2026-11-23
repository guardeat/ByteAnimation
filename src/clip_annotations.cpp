#include "validation.hpp"

#include <bytee/anim/clip.hpp>

#include <algorithm>
#include <cmath>
#include <span>
#include <utility>

// Clip annotations (contacts, sync markers, events) and the phase defined by the sync markers.

namespace bytee::anim {

namespace {

// `phase` wrapped into [0, segments).
[[nodiscard]] float wrap_phase(float phase, float segments) noexcept {
    float wrapped = std::fmod(phase, segments);
    if (wrapped < 0.0f) {
        wrapped += segments;
    }
    return wrapped;
}

// The segment a wrapped phase lies in (rounding may wrap a phase to exactly `count`: the last segment).
[[nodiscard]] std::size_t segment_of(float wrapped_phase, std::size_t count) noexcept {
    return std::min(static_cast<std::size_t>(wrapped_phase), count - 1);
}

struct Segment {
    float start = 0.0f;
    float end = 0.0f;
};

// Segment `segment` of `markers` (not empty): from its marker to the next one; the last segment ends at the first
// marker of the next loop.
[[nodiscard]] Segment segment_bounds(std::span<const float> markers, float duration, std::size_t segment) noexcept {
    const float end = segment + 1 < markers.size() ? markers[segment + 1] : markers[0] + duration;
    return {markers[segment], end};
}

} // namespace

bool Clip::in_contact(JointIndex joint, float time) const noexcept {
    const float t = wrap_time(time, Wrap::Loop);
    for (const Contact& contact : annotations_.contacts) {
        if (contact.joint != joint) {
            continue;
        }
        const bool inside = contact.start <= contact.end ? (t >= contact.start && t <= contact.end)
                                                         : (t >= contact.start || t <= contact.end);
        if (inside) {
            return true;
        }
    }
    return false;
}

Result<Clip> Clip::with_annotations(ClipAnnotations annotations) const {
    Clip clip = *this;
    if (Result<void> valid = clip.set_annotations(std::move(annotations)); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return clip;
}

Result<Clip> Clip::with_contacts(std::vector<Contact> contacts, std::vector<float> sync_markers) const {
    return with_annotations(
        {.contacts = std::move(contacts), .sync_markers = std::move(sync_markers), .events = annotations_.events});
}

Result<Clip> Clip::with_events(std::vector<ClipEvent> events) const {
    return with_annotations(
        {.contacts = annotations_.contacts, .sync_markers = annotations_.sync_markers, .events = std::move(events)});
}

Result<void> Clip::set_annotations(ClipAnnotations annotations) {
    if (Result<void> valid = detail::validate_annotations(annotations, name_, joint_count(), duration_); !valid) {
        return valid;
    }
    std::ranges::sort(annotations.contacts, [](const Contact& a, const Contact& b) {
        return a.joint != b.joint ? a.joint < b.joint : a.start < b.start;
    });
    std::ranges::stable_sort(annotations.events, {}, &ClipEvent::time);
    annotations_ = std::move(annotations);
    return {};
}

float Clip::phase_at(float time) const noexcept {
    if (duration_ <= 0.0f) {
        return 0.0f;
    }
    const float t = wrap_time(time, Wrap::Loop);
    const std::span<const float> markers = annotations_.sync_markers;
    if (markers.empty()) {
        return t / duration_;
    }
    // The last marker at or before t (before the first marker: the last one, a loop earlier).
    const auto next = std::ranges::upper_bound(markers, t);
    const std::size_t count = markers.size();
    const std::size_t segment =
        next == markers.begin() ? count - 1 : static_cast<std::size_t>(next - markers.begin()) - 1;
    Segment bounds = segment_bounds(markers, duration_, segment);
    if (t < bounds.start) { // before the first marker: inside the wrapped last segment
        bounds.start -= duration_;
        bounds.end -= duration_;
    }
    const float position = std::min(t, bounds.end);
    const float phase = static_cast<float>(segment) + (position - bounds.start) / (bounds.end - bounds.start);
    return phase < static_cast<float>(count) ? phase : 0.0f;
}

float Clip::time_at_phase(float phase) const noexcept {
    if (duration_ <= 0.0f) {
        return 0.0f;
    }
    const float wrapped = wrap_phase(phase, static_cast<float>(phase_segments()));
    const std::span<const float> markers = annotations_.sync_markers;
    if (markers.empty()) {
        return wrap_time(wrapped * duration_, Wrap::Loop);
    }
    const std::size_t segment = segment_of(wrapped, markers.size());
    const Segment bounds = segment_bounds(markers, duration_, segment);
    return wrap_time(bounds.start + (wrapped - static_cast<float>(segment)) * (bounds.end - bounds.start), Wrap::Loop);
}

float Clip::segment_duration(float phase) const noexcept {
    const std::span<const float> markers = annotations_.sync_markers;
    if (markers.size() < 2) {
        return duration_; // one segment: the whole loop
    }
    const float wrapped = wrap_phase(phase, static_cast<float>(markers.size()));
    const Segment bounds = segment_bounds(markers, duration_, segment_of(wrapped, markers.size()));
    return bounds.end - bounds.start;
}

} // namespace bytee::anim
