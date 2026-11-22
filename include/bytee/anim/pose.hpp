#pragma once

// Pose: one local transform and one stiffness per joint, stored structure-of-arrays.
//
// Stiffness in [0, 1] says how hard a joint holds its animated transform: 1 holds it fully (the default; without
// physics it has no visible effect), 0 is limp (physics alone decides), values in between act as a spring toward
// the animated pose. Every operation that produces poses defines what it does to stiffness.
//
// A pose allocates once (on construction) and is reused every frame.

#include <bytee/anim/config.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace bytee::anim {

inline constexpr float k_default_stiffness = 1.0f;

class Pose {
private:
    std::vector<math::Vec3> translations_;
    std::vector<math::Quat> rotations_;
    std::vector<math::Vec3> scales_;
    std::vector<float> stiffness_;

public:
    // An empty pose (no joints).
    Pose() = default;
    // The rest pose of `skeleton`, stiffness k_default_stiffness everywhere.
    explicit Pose(const Skeleton& skeleton);

    [[nodiscard]] std::size_t joint_count() const noexcept { return rotations_.size(); }

    [[nodiscard]] std::span<math::Vec3> translations() noexcept { return translations_; }
    [[nodiscard]] std::span<const math::Vec3> translations() const noexcept { return translations_; }
    [[nodiscard]] std::span<math::Quat> rotations() noexcept { return rotations_; }
    [[nodiscard]] std::span<const math::Quat> rotations() const noexcept { return rotations_; }
    [[nodiscard]] std::span<math::Vec3> scales() noexcept { return scales_; }
    [[nodiscard]] std::span<const math::Vec3> scales() const noexcept { return scales_; }
    [[nodiscard]] std::span<float> stiffness() noexcept { return stiffness_; }
    [[nodiscard]] std::span<const float> stiffness() const noexcept { return stiffness_; }

    // The local transform of `joint` (relative to its parent).
    [[nodiscard]] math::Transform local(JointIndex joint) const noexcept {
        BYTEE_ANIM_ASSERT(joint < joint_count(), "joint {} out of range [0, {})", joint, joint_count());
        return {translations_[joint], rotations_[joint], scales_[joint]};
    }

    void set_local(JointIndex joint, const math::Transform& transform) noexcept {
        BYTEE_ANIM_ASSERT(joint < joint_count(), "joint {} out of range [0, {})", joint, joint_count());
        translations_[joint] = transform.translation;
        rotations_[joint] = transform.rotation;
        scales_[joint] = transform.scale;
    }

    // Back to the rest pose of `skeleton` (same joint count; asserted) with default stiffness. No allocation.
    void reset_to_rest(const Skeleton& skeleton) noexcept;
};

// Blends `a` toward `b` by `weight` (0: a, 1: b) into `out`, per joint scaled by `mask[joint]` when a mask is given
// (empty span: no mask). Translations, scales and stiffness interpolate linearly, rotations with nlerp. All poses
// and the mask have the same joint count (asserted); `out` may be `a` or `b`. No allocation.
void blend_poses(const Pose& a, const Pose& b, float weight, std::span<const float> mask, Pose& out) noexcept;

// Adds the difference between `layer` and `reference` to `base`, scaled by `weight` (and `mask[joint]`), into `out`:
// rotations base * (reference^-1 * layer)^weight, translations base + (layer - reference) * weight, scales
// base * (layer / reference)^weight (linearly), stiffness base + (layer - reference) * weight clamped to [0, 1].
// Same joint counts (asserted); `out` may be `base`. No allocation.
void add_pose_delta(const Pose& base, const Pose& layer, const Pose& reference, float weight,
                    std::span<const float> mask, Pose& out) noexcept;

// Local -> model space: `model[i]` is joint i relative to the skeleton's root space. One forward pass (parents come
// first). `pose` and `model` have the skeleton's joint count (asserted). Like math::Transform composition, exact for
// uniform scale; use to_model_matrices when non-uniform scale must stay exact.
void to_model(const Skeleton& skeleton, const Pose& pose, std::span<math::Transform> model) noexcept;

// Local -> model space as matrices (exact for any scale; what skinning needs).
void to_model_matrices(const Skeleton& skeleton, const Pose& pose, std::span<math::Mat4> model) noexcept;

} // namespace bytee::anim
