#include <bytee/anim/inertializer.hpp>
#include <bytee/math/quat.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace bytee::anim {

namespace {

// Critically damped decay of `offset` toward 0 with velocity `velocity` over `seconds` (exact, so any frame rate
// gives the same curve). `damping` = 2 ln 2 / halflife: half of a resting offset is gone after `halflife`.
template <class Value_>
void decay(Value_& offset, Value_& velocity, float damping, float seconds) noexcept {
    const Value_ j = velocity + offset * damping;
    const float e = std::exp(-damping * seconds);
    offset = (offset + j * seconds) * e;
    velocity = (velocity - j * (damping * seconds)) * e;
}

[[nodiscard]] float damping_of(float halflife) noexcept {
    return 2.0f * std::numbers::ln2_v<float> / halflife;
}

} // namespace

Inertializer::Inertializer(const Skeleton& skeleton)
    : translation_offsets_(skeleton.joint_count())
    , translation_velocities_(skeleton.joint_count())
    , rotation_offsets_(skeleton.joint_count())
    , rotation_velocities_(skeleton.joint_count())
    , scale_offsets_(skeleton.joint_count())
    , scale_velocities_(skeleton.joint_count())
    , stiffness_offsets_(skeleton.joint_count())
    , stiffness_velocities_(skeleton.joint_count())
    , last_output_(skeleton)
    , previous_output_(skeleton) {}

void Inertializer::transition(const Pose& target, float halflife) noexcept {
    const std::size_t count = translation_offsets_.size();
    BYTEE_ANIM_ASSERT(target.joint_count() == count, "pose has {} joints, inertializer {}", target.joint_count(),
                      count);
    BYTEE_ANIM_ASSERT(halflife > 0.0f, "inertialization halflife {} is not positive", halflife);
    halflife_ = halflife;
    fresh_ = true;
    if (history_ == 0) {
        return; // nothing has been shown yet: no jump to hide
    }
    // The previous output's velocity (zero with a single recorded output), and that output extrapolated to now:
    // assume this frame is as long as the last one.
    const bool moving = history_ >= 2 && last_seconds_ > 0.0f;
    const float inverse_seconds = moving ? 1.0f / last_seconds_ : 0.0f;
    const float ahead = moving ? last_seconds_ : 0.0f;
    for (std::size_t i = 0; i < count; ++i) {
        const math::Vec3 translation_velocity =
            (last_output_.translations()[i] - previous_output_.translations()[i]) * inverse_seconds;
        const math::Vec3 angular_velocity =
            math::to_rotation_vector(last_output_.rotations()[i] * math::conjugate(previous_output_.rotations()[i])) *
            inverse_seconds;
        const math::Vec3 scale_velocity = (last_output_.scales()[i] - previous_output_.scales()[i]) * inverse_seconds;
        const float stiffness_velocity =
            (last_output_.stiffness()[i] - previous_output_.stiffness()[i]) * inverse_seconds;

        const math::Vec3 translation_now = last_output_.translations()[i] + translation_velocity * ahead;
        const math::Quat rotation_now =
            math::from_rotation_vector(angular_velocity * ahead) * last_output_.rotations()[i];
        const math::Vec3 scale_now = last_output_.scales()[i] + scale_velocity * ahead;
        const float stiffness_now = last_output_.stiffness()[i] + stiffness_velocity * ahead;

        translation_offsets_[i] = translation_now - target.translations()[i];
        rotation_offsets_[i] = math::to_rotation_vector(rotation_now * math::conjugate(target.rotations()[i]));
        scale_offsets_[i] = scale_now - target.scales()[i];
        stiffness_offsets_[i] = stiffness_now - target.stiffness()[i];
        // The new motion's own velocity is unknown at the switch: the offset carries the old motion's momentum.
        translation_velocities_[i] = translation_velocity;
        rotation_velocities_[i] = angular_velocity;
        scale_velocities_[i] = scale_velocity;
        stiffness_velocities_[i] = stiffness_velocity;
    }
}

void Inertializer::update(Pose& pose, float seconds) noexcept {
    const std::size_t count = translation_offsets_.size();
    BYTEE_ANIM_ASSERT(pose.joint_count() == count, "pose has {} joints, inertializer {}", pose.joint_count(), count);
    if (!fresh_) {
        const float damping = damping_of(halflife_);
        for (std::size_t i = 0; i < count; ++i) {
            decay(translation_offsets_[i], translation_velocities_[i], damping, seconds);
            decay(rotation_offsets_[i], rotation_velocities_[i], damping, seconds);
            decay(scale_offsets_[i], scale_velocities_[i], damping, seconds);
            decay(stiffness_offsets_[i], stiffness_velocities_[i], damping, seconds);
        }
    }
    fresh_ = false;

    const std::span<math::Vec3> translations = pose.translations();
    const std::span<math::Quat> rotations = pose.rotations();
    const std::span<math::Vec3> scales = pose.scales();
    const std::span<float> stiffness = pose.stiffness();
    for (std::size_t i = 0; i < count; ++i) {
        translations[i] += translation_offsets_[i];
        rotations[i] = math::normalize(math::from_rotation_vector(rotation_offsets_[i]) * rotations[i]);
        scales[i] += scale_offsets_[i];
        stiffness[i] = math::saturate(stiffness[i] + stiffness_offsets_[i]);
    }

    // Record the output (swap keeps both buffers allocated; the copy reuses the capacity).
    std::swap(previous_output_, last_output_);
    last_output_ = pose;
    last_seconds_ = seconds;
    history_ = std::min<std::size_t>(history_ + 1, 2);
}

void Inertializer::reset() noexcept {
    std::ranges::fill(translation_offsets_, math::Vec3{});
    std::ranges::fill(translation_velocities_, math::Vec3{});
    std::ranges::fill(rotation_offsets_, math::Vec3{});
    std::ranges::fill(rotation_velocities_, math::Vec3{});
    std::ranges::fill(scale_offsets_, math::Vec3{});
    std::ranges::fill(scale_velocities_, math::Vec3{});
    std::ranges::fill(stiffness_offsets_, 0.0f);
    std::ranges::fill(stiffness_velocities_, 0.0f);
    history_ = 0;
    fresh_ = false;
}

bool Inertializer::is_active() const noexcept {
    constexpr float k_noticeable = 1e-5f;
    for (std::size_t i = 0; i < translation_offsets_.size(); ++i) {
        if (math::length_squared(translation_offsets_[i]) > k_noticeable * k_noticeable ||
            math::length_squared(rotation_offsets_[i]) > k_noticeable * k_noticeable ||
            math::length_squared(scale_offsets_[i]) > k_noticeable * k_noticeable ||
            math::abs(stiffness_offsets_[i]) > k_noticeable) {
            return true;
        }
    }
    return false;
}

} // namespace bytee::anim
