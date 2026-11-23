#include "validation.hpp"

#include <bytee/anim/clip_builder.hpp>

#include <algorithm>
#include <concepts>
#include <utility>

namespace bytee::anim {

namespace {

template <class Value_>
void add_track(detail::Tracks<Value_>& tracks, std::string_view joint, KeySpan<Value_> keys,
               Interpolation interpolation) {
    tracks.push_back({std::string{joint}, {keys.keys().begin(), keys.keys().end()}, interpolation});
}

template <class Value_>
[[nodiscard]] float last_key_time(const detail::Tracks<Value_>& tracks) noexcept {
    float last = 0.0f;
    for (const detail::Track<Value_>& track : tracks) {
        if (!track.keys.empty()) {
            last = std::max(last, track.keys.back().time);
        }
    }
    return last;
}

// The rest value of every joint for each channel: what a channel without a track holds.
template <class Value_>
using Values = std::vector<Value_>;

[[nodiscard]] detail::PerChannel<Values> rest_values(const Skeleton& skeleton) {
    detail::PerChannel<Values> rest;
    for (const math::Transform& transform : skeleton.rest_pose()) {
        rest.translations.push_back(transform.translation);
        rest.rotations.push_back(transform.rotation);
        rest.scales.push_back(transform.scale);
    }
    rest.stiffness.assign(skeleton.joint_count(), k_default_stiffness);
    return rest;
}

// Validates the tracks of one channel and lays them out for every joint: the tracks' keys, and a single key with the
// rest value for joints without a track.
template <class Value_>
[[nodiscard]] Result<void> build_channel(const Skeleton& skeleton, std::string_view channel,
                                         const detail::Tracks<Value_>& tracks, const Values<Value_>& rest,
                                         float duration, detail::Channel<Value_>& out) {
    const std::size_t count = skeleton.joint_count();
    std::vector<const detail::Track<Value_>*> track_of(count, nullptr); // per joint; null: no track
    std::size_t key_total = 0;
    for (const detail::Track<Value_>& track : tracks) {
        const std::optional<JointIndex> joint = skeleton.find_joint(track.joint);
        if (!joint) {
            return make_error(ErrorCode::InvalidData, "{} track for unknown joint '{}'", channel, track.joint);
        }
        if (track_of[*joint] != nullptr) {
            return make_error(ErrorCode::InvalidData, "two {} tracks for joint '{}'", channel, track.joint);
        }
        track_of[*joint] = &track;
        const Result<void> valid = detail::validate_track<Value_>(
            channel, track.joint, track.keys.size(), [&](std::size_t k) { return track.keys[k]; }, duration);
        if (!valid) {
            return valid;
        }
        key_total += track.keys.size();
    }

    out.offsets.reserve(count + 1);
    out.times.reserve(key_total + count);
    out.values.reserve(key_total + count);
    out.interpolation.reserve(count);
    for (std::size_t joint = 0; joint < count; ++joint) {
        out.offsets.push_back(static_cast<std::uint32_t>(out.times.size()));
        const detail::Track<Value_>* const track = track_of[joint];
        if (track == nullptr) {
            out.times.push_back(0.0f);
            out.values.push_back(rest[joint]);
            out.interpolation.push_back(Interpolation::Step);
            continue;
        }
        for (const Key<Value_>& key : track->keys) {
            out.times.push_back(key.time);
            if constexpr (std::same_as<Value_, math::Quat>) {
                out.values.push_back(math::normalize(key.value));
            } else {
                out.values.push_back(key.value);
            }
        }
        out.interpolation.push_back(track->interpolation);
    }
    out.offsets.push_back(static_cast<std::uint32_t>(out.times.size()));
    return {};
}

} // namespace

ClipBuilder::ClipBuilder(const Skeleton& skeleton, std::string name)
    : skeleton_(&skeleton)
    , name_(std::move(name)) {}

ClipBuilder& ClipBuilder::duration(float seconds) {
    duration_ = seconds;
    return *this;
}

ClipBuilder& ClipBuilder::event(std::string name, float time) {
    events_.push_back({std::move(name), time});
    return *this;
}

ClipBuilder& ClipBuilder::translation(std::string_view joint, KeySpan<math::Vec3> keys, Interpolation interpolation) {
    add_track(tracks_.translations, joint, keys, interpolation);
    return *this;
}

ClipBuilder& ClipBuilder::rotation(std::string_view joint, KeySpan<math::Quat> keys, Interpolation interpolation) {
    add_track(tracks_.rotations, joint, keys, interpolation);
    return *this;
}

ClipBuilder& ClipBuilder::scale(std::string_view joint, KeySpan<math::Vec3> keys, Interpolation interpolation) {
    add_track(tracks_.scales, joint, keys, interpolation);
    return *this;
}

ClipBuilder& ClipBuilder::stiffness(std::string_view joint, KeySpan<float> keys, Interpolation interpolation) {
    add_track(tracks_.stiffness, joint, keys, interpolation);
    return *this;
}

Result<Clip> ClipBuilder::build() const {
    float duration = 0.0f;
    if (duration_) {
        duration = *duration_;
        if (!detail::is_valid_duration(duration)) {
            return make_error(ErrorCode::InvalidArgument, "clip '{}' has an invalid duration {}", name_, duration);
        }
    } else {
        duration = std::max({last_key_time(tracks_.translations), last_key_time(tracks_.rotations),
                             last_key_time(tracks_.scales), last_key_time(tracks_.stiffness)});
    }

    Clip clip;
    clip.name_ = name_;
    clip.duration_ = duration;
    clip.skeleton_fingerprint_ = skeleton_->fingerprint();
    const detail::PerChannel<Values> rest = rest_values(*skeleton_);
    const Result<void> built = detail::for_each_channel(
        [&](std::string_view channel, const auto& tracks, const auto& rest_value, auto& out) {
            return build_channel(*skeleton_, channel, tracks, rest_value, duration, out);
        },
        tracks_, rest, clip.channels_);
    if (!built) {
        return std::unexpected{built.error()};
    }
    if (Result<void> annotated = clip.set_annotations({.events = events_}); !annotated) {
        return std::unexpected{std::move(annotated.error())};
    }
    return clip;
}

} // namespace bytee::anim
