#pragma once

// Inertializer: switch motions instantly; the difference fades out smoothly (inertialization).
//
//   anim::Inertializer inertia{skeleton};
//   // every frame:
//   state.evaluate(pose);                    // the motion that plays now
//   if (switched) inertia.transition(pose);  // the jump from the previous output becomes an offset ...
//   inertia.update(pose, dt);                // ... that decays over time; `pose` becomes the output
//
// At a transition, the offset per joint is (previous output extrapolated to now with its velocity) - (new pose), with
// the previous output's velocity as the offset's velocity. Every frame the offset decays like a critically damped
// spring (D. Bollo, "Inertialization", GDC 2016; D. Holden, "Spring-It-On", 2021) and is added to the new motion:
// no crossfade setup, the old motion is never evaluated again, and transitions during transitions are seamless
// (the offset is taken from the actual output). Translation, rotation (as a rotation vector), scale and stiffness are
// all inertialized.

#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <vector>

namespace bytee::anim {

inline constexpr float k_default_inertialization_halflife = 0.1f; // seconds until half of a jump has faded

class Inertializer {
private:
    // An offset (output - target) of one channel and its velocity.
    template <class Value_>
    struct Offset {
        Value_ value{};
        Value_ velocity{};
    };
    // Every channel of one joint: the update reads and writes them together, so they sit together.
    struct JointOffset {
        Offset<math::Vec3> translation;
        Offset<math::Vec3> rotation; // rotation vectors: output = exp(offset) * target
        Offset<math::Vec3> scale;
        Offset<float> stiffness;
    };

    std::vector<JointOffset> offsets_; // per joint
    Pose last_output_;
    Pose previous_output_;
    float last_seconds_ = 0.0f; // time between previous_output_ and last_output_
    std::size_t history_ = 0;   // outputs recorded (0, 1 or 2+)
    float halflife_ = k_default_inertialization_halflife;
    bool fresh_ = false; // a transition happened since the last update: do not decay before applying

public:
    explicit Inertializer(const Skeleton& skeleton);

    // Starts a transition to `target`, the new motion's pose for this frame (before update()). The offset fades with
    // `halflife` seconds (> 0; asserted). Without recorded outputs (the first frame) there is nothing to fade.
    void transition(const Pose& target, float halflife = k_default_inertialization_halflife) noexcept;

    // Decays the offset by `seconds` (except right after a transition), adds it to `pose` (this frame's target) in
    // place and records the result as the output. No allocation.
    void update(Pose& pose, float seconds) noexcept;

    // Forgets the offset and the recorded outputs (e.g. after a teleport).
    void reset() noexcept;

    // True while some offset is still noticeable.
    [[nodiscard]] bool is_active() const noexcept;
};

} // namespace bytee::anim
