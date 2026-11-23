#include "program_lanes.hpp"

#include <algorithm>
#include <cmath>

namespace bytee::anim::detail {

namespace {

[[nodiscard]] JointDelta delta_between(const math::Transform& from, const math::Transform& to) noexcept {
    return {to.translation - from.translation, to.rotation * math::conjugate(from.rotation)};
}

// `first`, then `second`.
[[nodiscard]] JointDelta then(const JointDelta& first, const JointDelta& second) noexcept {
    return {first.translation + second.translation, second.rotation * first.rotation};
}

// `joint`'s delta over [time - advance, time] in `clip` (time already wrapped): looping clips add a full loop's
// movement per seam crossed.
[[nodiscard]] JointDelta clip_delta(const Clip& clip, JointIndex joint, float time, float advance, Wrap wrap) noexcept {
    const auto at = [&](float t) { return clip.sample_joint(joint, t, Wrap::Clamp); };
    const float duration = clip.duration();
    if (advance == 0.0f || duration <= 0.0f) {
        return {};
    }
    if (wrap == Wrap::Clamp) {
        return delta_between(at(std::clamp(time - advance, 0.0f, duration)), at(time));
    }
    const float start = time - advance; // unwrapped
    const float loops = std::floor(start / duration);
    const float start_in_clip = start - loops * duration;
    const auto crossings = static_cast<int>(advance > 0.0f ? -loops : loops);
    if (crossings == 0) {
        return delta_between(at(start_in_clip), at(time));
    }
    // Forwards over the end: to the end, whole loops, then from the start; backwards over the start: the mirror.
    const math::Transform seam_from = advance > 0.0f ? at(duration) : at(0.0f);
    const math::Transform seam_to = advance > 0.0f ? at(0.0f) : at(duration);
    JointDelta total = delta_between(at(start_in_clip), seam_from);
    for (int i = 1; i < crossings; ++i) {
        total = then(total, delta_between(seam_to, seam_from));
    }
    return then(total, delta_between(seam_to, at(time)));
}

} // namespace

void DeltaLane::clip(std::uint32_t slot, JointDelta& entry) const noexcept {
    const ClipSlot& clip = program_.clip_slots[slot];
    entry = clip_delta(*clip.clip, joint_, times_[slot], advances_[slot], clip.synced ? Wrap::Loop : clip.options.wrap);
}

void DeltaLane::additive(JointDelta& base, const JointDelta& layer, const JointDelta& reference, float weight,
                         MaskView mask) const noexcept {
    const float w = masked(weight, mask);
    base = {base.translation + (layer.translation - reference.translation) * w,
            math::normalize(base.rotation *
                            math::nlerp(math::Quat{}, math::conjugate(reference.rotation) * layer.rotation, w))};
}

} // namespace bytee::anim::detail
