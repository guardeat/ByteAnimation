#include <bytee/anim/clip.hpp>

#include <algorithm>
#include <cmath>
#include <concepts>
#include <iterator>
#include <optional>
#include <utility>

namespace bytee::anim {

namespace {

[[nodiscard]] bool is_finite(float value) noexcept {
    return std::isfinite(value);
}
[[nodiscard]] bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
[[nodiscard]] bool is_finite(math::Quat q) noexcept {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

[[nodiscard]] float interpolate(float a, float b, float t) noexcept {
    return math::lerp(a, b, t);
}
[[nodiscard]] math::Vec3 interpolate(math::Vec3 a, math::Vec3 b, float t) noexcept {
    return math::lerp(a, b, t);
}
[[nodiscard]] math::Quat interpolate(math::Quat a, math::Quat b, float t) noexcept {
    return math::nlerp(a, b, t);
}

// Joint `joint`'s value of `channel` at `time` (already wrapped into the clip).
template <class Value_>
[[nodiscard]] Value_ sample_channel(const detail::Channel<Value_>& channel, std::size_t joint, float time) noexcept {
    const std::uint32_t begin = channel.offsets[joint];
    const std::uint32_t end = channel.offsets[joint + 1];
    const float* const times = channel.times.data();
    if (end - begin == 1 || time <= times[begin]) {
        return channel.values[begin];
    }
    // The first key after `time`; the segment is [next - 1, next].
    const float* const next = std::upper_bound(times + begin, times + end, time);
    if (next == times + end) {
        return channel.values[end - 1];
    }
    const auto i = static_cast<std::size_t>(next - times) - 1;
    if (channel.interpolation[joint] == Interpolation::Step) {
        return channel.values[i];
    }
    const float t = (time - times[i]) / (times[i + 1] - times[i]);
    return interpolate(channel.values[i], channel.values[i + 1], t);
}

template <class Tracks_>
[[nodiscard]] float last_key_time(const Tracks_& tracks) noexcept {
    float last = 0.0f;
    for (const auto& track : tracks) {
        if (!track.keys.empty()) {
            last = std::max(last, track.keys.back().time);
        }
    }
    return last;
}

} // namespace

float Clip::wrap_time(float time, Wrap wrap) const noexcept {
    if (wrap == Wrap::Clamp) {
        return std::clamp(time, 0.0f, duration_);
    }
    if (duration_ <= 0.0f) {
        return 0.0f;
    }
    float wrapped = std::fmod(time, duration_);
    if (wrapped < 0.0f) {
        wrapped += duration_;
    }
    // Adding the duration to a tiny negative remainder can round up to the duration itself.
    return wrapped < duration_ ? wrapped : 0.0f;
}

void Clip::sample(float time, Pose& pose, Wrap wrap) const noexcept {
    const std::size_t count = joint_count();
    BYTEE_ANIM_ASSERT(pose.joint_count() == count, "pose has {} joints, clip '{}' {}", pose.joint_count(), name_,
                      count);
    const float t = wrap_time(time, wrap);
    const std::span<math::Vec3> translations = pose.translations();
    const std::span<math::Quat> rotations = pose.rotations();
    const std::span<math::Vec3> scales = pose.scales();
    const std::span<float> stiffness = pose.stiffness();
    for (std::size_t joint = 0; joint < count; ++joint) {
        translations[joint] = sample_channel(translations_, joint, t);
        rotations[joint] = sample_channel(rotations_, joint, t);
        scales[joint] = sample_channel(scales_, joint, t);
        stiffness[joint] = sample_channel(stiffness_, joint, t);
    }
}

math::Transform Clip::sample_joint(JointIndex joint, float time, Wrap wrap) const noexcept {
    BYTEE_ANIM_ASSERT(joint < joint_count(), "joint {} out of range [0, {})", joint, joint_count());
    const float t = wrap_time(time, wrap);
    return {sample_channel(translations_, joint, t), sample_channel(rotations_, joint, t),
            sample_channel(scales_, joint, t)};
}

Result<Clip> Clip::with_events(std::vector<ClipEvent> events) const {
    for (const ClipEvent& event : events) {
        if (event.name.empty()) {
            return make_error(ErrorCode::InvalidData, "clip '{}' has an event without a name", name_);
        }
        if (!std::isfinite(event.time) || event.time < 0.0f || event.time > duration_) {
            return make_error(ErrorCode::InvalidData, "event '{}' at {}s is outside [0, {}]", event.name, event.time,
                              duration_);
        }
    }
    std::ranges::stable_sort(events, {}, &ClipEvent::time);
    Clip clip = *this;
    clip.events_ = std::move(events);
    return clip;
}

bool Clip::in_contact(JointIndex joint, float time) const noexcept {
    const float t = wrap_time(time, Wrap::Loop);
    for (const Contact& contact : contacts_) {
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

Result<Clip> Clip::with_contacts(std::vector<Contact> contacts, std::vector<float> sync_markers) const {
    for (const Contact& contact : contacts) {
        if (contact.joint >= joint_count()) {
            return make_error(ErrorCode::InvalidData, "contact for joint {} of a {}-joint clip", contact.joint,
                              joint_count());
        }
        for (const float time : {contact.start, contact.end}) {
            if (!std::isfinite(time) || time < 0.0f || time > duration_) {
                return make_error(ErrorCode::InvalidData, "contact time {} outside [0, {}]", time, duration_);
            }
        }
    }
    for (std::size_t i = 0; i < sync_markers.size(); ++i) {
        const float marker = sync_markers[i];
        if (!std::isfinite(marker) || marker < 0.0f || marker >= duration_ ||
            (i > 0 && marker <= sync_markers[i - 1])) {
            return make_error(ErrorCode::InvalidData,
                              "sync markers must be distinct, sorted and in [0, {}) (marker {} is {})", duration_, i,
                              marker);
        }
    }
    std::ranges::sort(contacts, [](const Contact& a, const Contact& b) {
        return a.joint != b.joint ? a.joint < b.joint : a.start < b.start;
    });
    Clip clip = *this;
    clip.contacts_ = std::move(contacts);
    clip.sync_markers_ = std::move(sync_markers);
    return clip;
}

float Clip::phase_at(float time) const noexcept {
    if (duration_ <= 0.0f) {
        return 0.0f;
    }
    const float t = wrap_time(time, Wrap::Loop);
    if (sync_markers_.empty()) {
        return t / duration_;
    }
    // The last marker at or before t (before the first marker: the last one, a loop earlier).
    const auto next = std::upper_bound(sync_markers_.begin(), sync_markers_.end(), t);
    const std::size_t count = sync_markers_.size();
    const std::size_t segment =
        next == sync_markers_.begin() ? count - 1 : static_cast<std::size_t>(next - sync_markers_.begin()) - 1;
    float start = sync_markers_[segment];
    float end = segment + 1 < count ? sync_markers_[segment + 1] : sync_markers_[0] + duration_;
    float position = t;
    if (position < start) { // before the first marker: inside the wrapped last segment
        start -= duration_;
        end -= duration_;
    }
    if (position > end) {
        position = end;
    }
    const float phase = static_cast<float>(segment) + (position - start) / (end - start);
    return phase < static_cast<float>(count) ? phase : 0.0f;
}

float Clip::time_at_phase(float phase) const noexcept {
    if (duration_ <= 0.0f) {
        return 0.0f;
    }
    const auto segments = static_cast<float>(phase_segments());
    float wrapped = std::fmod(phase, segments);
    if (wrapped < 0.0f) {
        wrapped += segments;
    }
    if (sync_markers_.empty()) {
        return wrap_time(wrapped * duration_, Wrap::Loop);
    }
    const std::size_t count = sync_markers_.size();
    const auto segment = std::min(static_cast<std::size_t>(wrapped), count - 1);
    const float start = sync_markers_[segment];
    const float end = segment + 1 < count ? sync_markers_[segment + 1] : sync_markers_[0] + duration_;
    return wrap_time(start + (wrapped - static_cast<float>(segment)) * (end - start), Wrap::Loop);
}

float Clip::segment_duration(float phase) const noexcept {
    if (sync_markers_.size() < 2) {
        return duration_; // one segment: the whole loop
    }
    const auto segments = static_cast<float>(sync_markers_.size());
    float wrapped = std::fmod(phase, segments);
    if (wrapped < 0.0f) {
        wrapped += segments;
    }
    const std::size_t count = sync_markers_.size();
    const auto segment = std::min(static_cast<std::size_t>(wrapped), count - 1);
    const float end = segment + 1 < count ? sync_markers_[segment + 1] : sync_markers_[0] + duration_;
    return end - sync_markers_[segment];
}

ClipBuilder::ClipBuilder(const Skeleton& skeleton, std::string name)
    : skeleton_(&skeleton)
    , name_(std::move(name)) {}

ClipBuilder& ClipBuilder::event(std::string name, float time) {
    events_.push_back({std::move(name), time});
    return *this;
}

ClipBuilder& ClipBuilder::duration(float seconds) {
    duration_ = seconds;
    return *this;
}

ClipBuilder& ClipBuilder::translation(std::string_view joint, std::span<const TranslationKey> keys,
                                      Interpolation interpolation) {
    translations_.push_back({std::string{joint}, {keys.begin(), keys.end()}, interpolation});
    return *this;
}

ClipBuilder& ClipBuilder::rotation(std::string_view joint, std::span<const RotationKey> keys,
                                   Interpolation interpolation) {
    rotations_.push_back({std::string{joint}, {keys.begin(), keys.end()}, interpolation});
    return *this;
}

ClipBuilder& ClipBuilder::scale(std::string_view joint, std::span<const ScaleKey> keys, Interpolation interpolation) {
    scales_.push_back({std::string{joint}, {keys.begin(), keys.end()}, interpolation});
    return *this;
}

ClipBuilder& ClipBuilder::stiffness(std::string_view joint, std::span<const StiffnessKey> keys,
                                    Interpolation interpolation) {
    stiffness_.push_back({std::string{joint}, {keys.begin(), keys.end()}, interpolation});
    return *this;
}

template <class Value_>
Result<detail::Channel<Value_>> ClipBuilder::build_channel(std::string_view channel,
                                                           const std::vector<Track<Value_>>& tracks,
                                                           std::span<const Value_> rest, float duration) const {
    const std::size_t count = skeleton_->joint_count();
    constexpr std::size_t k_no_track = static_cast<std::size_t>(-1);
    std::vector<std::size_t> track_of(count, k_no_track);

    std::size_t key_total = 0;
    for (std::size_t t = 0; t < tracks.size(); ++t) {
        const Track<Value_>& track = tracks[t];
        const std::optional<JointIndex> joint = skeleton_->find_joint(track.joint);
        if (!joint) {
            return make_error(ErrorCode::InvalidData, "{} track for unknown joint '{}'", channel, track.joint);
        }
        if (track_of[*joint] != k_no_track) {
            return make_error(ErrorCode::InvalidData, "two {} tracks for joint '{}'", channel, track.joint);
        }
        track_of[*joint] = t;
        if (track.keys.empty()) {
            return make_error(ErrorCode::InvalidData, "{} track of joint '{}' has no keys", channel, track.joint);
        }
        for (std::size_t k = 0; k < track.keys.size(); ++k) {
            const Key<Value_>& key = track.keys[k];
            if (!is_finite(key.time) || key.time < 0.0f) {
                return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' has an invalid time {}", channel, k,
                                  track.joint, key.time);
            }
            if (k > 0 && key.time <= track.keys[k - 1].time) {
                return make_error(ErrorCode::InvalidData, "{} keys of joint '{}' are not in increasing time order",
                                  channel, track.joint);
            }
            if (key.time > duration) {
                return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' at {}s is after the duration {}s",
                                  channel, k, track.joint, key.time, duration);
            }
            if (!is_finite(key.value)) {
                return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' is not finite", channel, k,
                                  track.joint);
            }
            if constexpr (std::same_as<Value_, math::Quat>) {
                if (math::length_squared(key.value) <= 0.0f) {
                    return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' is a zero quaternion", channel,
                                      k, track.joint);
                }
            }
            if constexpr (std::same_as<Value_, float>) {
                if (key.value < 0.0f || key.value > 1.0f) {
                    return make_error(ErrorCode::InvalidData, "{} key {} of joint '{}' is {}, outside [0, 1]", channel,
                                      k, track.joint, key.value);
                }
            }
        }
        key_total += track.keys.size();
    }

    detail::Channel<Value_> result;
    result.offsets.reserve(count + 1);
    result.times.reserve(key_total + count);
    result.values.reserve(key_total + count);
    result.interpolation.reserve(count);
    for (std::size_t joint = 0; joint < count; ++joint) {
        result.offsets.push_back(static_cast<std::uint32_t>(result.times.size()));
        if (track_of[joint] == k_no_track) {
            result.times.push_back(0.0f);
            result.values.push_back(rest[joint]);
            result.interpolation.push_back(Interpolation::Step);
            continue;
        }
        const Track<Value_>& track = tracks[track_of[joint]];
        for (const Key<Value_>& key : track.keys) {
            result.times.push_back(key.time);
            if constexpr (std::same_as<Value_, math::Quat>) {
                result.values.push_back(math::normalize(key.value));
            } else {
                result.values.push_back(key.value);
            }
        }
        result.interpolation.push_back(track.interpolation);
    }
    result.offsets.push_back(static_cast<std::uint32_t>(result.times.size()));
    return result;
}

Result<Clip> ClipBuilder::build() const {
    float duration = 0.0f;
    if (duration_) {
        duration = *duration_;
        if (!std::isfinite(duration) || duration < 0.0f) {
            return make_error(ErrorCode::InvalidArgument, "clip '{}' has an invalid duration {}", name_, duration);
        }
    } else {
        duration = std::max({last_key_time(translations_), last_key_time(rotations_), last_key_time(scales_),
                             last_key_time(stiffness_)});
    }

    const std::span<const math::Transform> rest = skeleton_->rest_pose();
    std::vector<math::Vec3> rest_translations;
    std::vector<math::Quat> rest_rotations;
    std::vector<math::Vec3> rest_scales;
    rest_translations.reserve(rest.size());
    rest_rotations.reserve(rest.size());
    rest_scales.reserve(rest.size());
    for (const math::Transform& transform : rest) {
        rest_translations.push_back(transform.translation);
        rest_rotations.push_back(transform.rotation);
        rest_scales.push_back(transform.scale);
    }
    const std::vector<float> rest_stiffness(rest.size(), k_default_stiffness);

    Clip clip;
    clip.name_ = name_;
    clip.duration_ = duration;
    clip.skeleton_fingerprint_ = skeleton_->fingerprint();
    Result<detail::Channel<math::Vec3>> translations =
        build_channel<math::Vec3>("translation", translations_, rest_translations, duration);
    if (!translations) {
        return std::unexpected{std::move(translations.error())};
    }
    Result<detail::Channel<math::Quat>> rotations =
        build_channel<math::Quat>("rotation", rotations_, rest_rotations, duration);
    if (!rotations) {
        return std::unexpected{std::move(rotations.error())};
    }
    Result<detail::Channel<math::Vec3>> scales = build_channel<math::Vec3>("scale", scales_, rest_scales, duration);
    if (!scales) {
        return std::unexpected{std::move(scales.error())};
    }
    Result<detail::Channel<float>> stiffness = build_channel<float>("stiffness", stiffness_, rest_stiffness, duration);
    if (!stiffness) {
        return std::unexpected{std::move(stiffness.error())};
    }
    clip.translations_ = *std::move(translations);
    clip.rotations_ = *std::move(rotations);
    clip.scales_ = *std::move(scales);
    clip.stiffness_ = *std::move(stiffness);
    if (events_.empty()) {
        return clip;
    }
    return clip.with_events(events_);
}

} // namespace bytee::anim
