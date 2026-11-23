#include <bytee/anim/clip.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

namespace bytee::anim {

namespace {

[[nodiscard]] float interpolate(float a, float b, float t) noexcept {
    return math::lerp(a, b, t);
}
[[nodiscard]] math::Vec3 interpolate(math::Vec3 a, math::Vec3 b, float t) noexcept {
    return math::lerp(a, b, t);
}
[[nodiscard]] math::Quat interpolate(math::Quat a, math::Quat b, float t) noexcept {
    return math::nlerp(a, b, t);
}

// The last key in [begin, end) at or before `time`, given times[begin] <= time (what std::upper_bound - 1 finds). A
// binary search whose loop compiles to conditional moves: no unpredictable branches, about 20% faster sampling than
// std::upper_bound (bytee_anim_benchmarks).
[[nodiscard]] std::size_t last_key_at_or_before(const float* times, std::size_t begin, std::size_t end,
                                                float time) noexcept {
    std::size_t first = begin;
    std::size_t count = end - begin;
    while (count > 1) {
        const std::size_t half = count / 2;
        first = time < times[first + half] ? first : first + half; // as std::upper_bound, also for NaN
        count -= half;
    }
    return first;
}

// Joint `joint`'s value of `channel` at `time` (already wrapped into the clip).
template <class Value_>
[[nodiscard]] Value_ sample_track(const detail::Channel<Value_>& channel, std::size_t joint, float time) noexcept {
    const std::uint32_t begin = channel.offsets[joint];
    const std::uint32_t end = channel.offsets[joint + 1];
    const float* const times = channel.times.data();
    const Value_* const values = channel.values.data();
    if (end - begin == 1 || time <= times[begin]) {
        return values[begin];
    }
    const std::size_t i = last_key_at_or_before(times, begin, end, time);
    // After the last key the track holds its value; Step holds it until the next key.
    if (i == end - 1 || channel.interpolation[joint] == Interpolation::Step) {
        return values[i];
    }
    const float t = (time - times[i]) / (times[i + 1] - times[i]);
    return interpolate(values[i], values[i + 1], t);
}

// Every joint's value of `channel` at `time` into `out`. One channel at a time keeps each loop on one set of arrays.
template <class Value_>
void sample_channel(const detail::Channel<Value_>& channel, float time, std::span<Value_> out) noexcept {
    for (std::size_t joint = 0; joint < out.size(); ++joint) {
        out[joint] = sample_track(channel, joint, time);
    }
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
    BYTEE_ANIM_ASSERT(pose.joint_count() == joint_count(), "pose has {} joints, clip '{}' {}", pose.joint_count(),
                      name_, joint_count());
    const float t = wrap_time(time, wrap);
    sample_channel(channels_.translations, t, pose.translations());
    sample_channel(channels_.rotations, t, pose.rotations());
    sample_channel(channels_.scales, t, pose.scales());
    sample_channel(channels_.stiffness, t, pose.stiffness());
}

math::Transform Clip::sample_joint(JointIndex joint, float time, Wrap wrap) const noexcept {
    BYTEE_ANIM_ASSERT(joint < joint_count(), "joint {} out of range [0, {})", joint, joint_count());
    const float t = wrap_time(time, wrap);
    return {sample_track(channels_.translations, joint, t), sample_track(channels_.rotations, joint, t),
            sample_track(channels_.scales, joint, t)};
}

} // namespace bytee::anim
