#include <bytee/anim/pose.hpp>

#include <algorithm>

namespace bytee::anim {

Pose::Pose(const Skeleton& skeleton)
    : translations_(skeleton.joint_count())
    , rotations_(skeleton.joint_count())
    , scales_(skeleton.joint_count())
    , stiffness_(skeleton.joint_count()) {
    reset_to_rest(skeleton);
}

void Pose::reset_to_rest(const Skeleton& skeleton) noexcept {
    BYTEE_ANIM_ASSERT(skeleton.joint_count() == joint_count(), "pose has {} joints, skeleton {}", joint_count(),
                      skeleton.joint_count());
    const std::span<const math::Transform> rest = skeleton.rest_pose();
    for (std::size_t i = 0; i < rest.size(); ++i) {
        translations_[i] = rest[i].translation;
        rotations_[i] = rest[i].rotation;
        scales_[i] = rest[i].scale;
    }
    std::ranges::fill(stiffness_, k_default_stiffness);
}

namespace {

void check_counts(std::size_t count, std::size_t other, std::span<const float> mask) noexcept {
    BYTEE_ANIM_ASSERT(other == count, "poses have {} and {} joints", count, other);
    BYTEE_ANIM_ASSERT(mask.empty() || mask.size() == count, "mask has {} joints, poses {}", mask.size(), count);
    static_cast<void>(count);
    static_cast<void>(other);
    static_cast<void>(mask);
}

} // namespace

void blend_poses(const Pose& a, const Pose& b, float weight, std::span<const float> mask, Pose& out) noexcept {
    const std::size_t count = a.joint_count();
    check_counts(count, b.joint_count(), mask);
    check_counts(count, out.joint_count(), mask);
    const std::span<math::Vec3> translations = out.translations();
    const std::span<math::Quat> rotations = out.rotations();
    const std::span<math::Vec3> scales = out.scales();
    const std::span<float> stiffness = out.stiffness();
    for (std::size_t i = 0; i < count; ++i) {
        const float w = mask.empty() ? weight : weight * mask[i];
        translations[i] = math::lerp(a.translations()[i], b.translations()[i], w);
        rotations[i] = math::nlerp(a.rotations()[i], b.rotations()[i], w);
        scales[i] = math::lerp(a.scales()[i], b.scales()[i], w);
        stiffness[i] = math::lerp(a.stiffness()[i], b.stiffness()[i], w);
    }
}

void add_pose_delta(const Pose& base, const Pose& layer, const Pose& reference, float weight,
                    std::span<const float> mask, Pose& out) noexcept {
    const std::size_t count = base.joint_count();
    check_counts(count, layer.joint_count(), mask);
    check_counts(count, reference.joint_count(), mask);
    check_counts(count, out.joint_count(), mask);
    const std::span<math::Vec3> translations = out.translations();
    const std::span<math::Quat> rotations = out.rotations();
    const std::span<math::Vec3> scales = out.scales();
    const std::span<float> stiffness = out.stiffness();
    constexpr math::Vec3 k_one{1.0f, 1.0f, 1.0f};
    for (std::size_t i = 0; i < count; ++i) {
        const float w = mask.empty() ? weight : weight * mask[i];
        const math::Quat delta = math::conjugate(reference.rotations()[i]) * layer.rotations()[i];
        const math::Vec3 reference_scale = reference.scales()[i];
        const math::Vec3 scale_ratio{reference_scale.x != 0.0f ? layer.scales()[i].x / reference_scale.x : 1.0f,
                                     reference_scale.y != 0.0f ? layer.scales()[i].y / reference_scale.y : 1.0f,
                                     reference_scale.z != 0.0f ? layer.scales()[i].z / reference_scale.z : 1.0f};
        translations[i] = base.translations()[i] + (layer.translations()[i] - reference.translations()[i]) * w;
        rotations[i] = math::normalize(base.rotations()[i] * math::nlerp(math::Quat{}, delta, w));
        scales[i] = base.scales()[i] * math::lerp(k_one, scale_ratio, w);
        stiffness[i] = math::saturate(base.stiffness()[i] + (layer.stiffness()[i] - reference.stiffness()[i]) * w);
    }
}

void to_model(const Skeleton& skeleton, const Pose& pose, std::span<math::Transform> model) noexcept {
    const std::size_t count = skeleton.joint_count();
    BYTEE_ANIM_ASSERT(pose.joint_count() == count, "pose has {} joints, skeleton {}", pose.joint_count(), count);
    BYTEE_ANIM_ASSERT(model.size() == count, "model output has {} entries, skeleton {} joints", model.size(), count);
    const std::span<const JointIndex> parents = skeleton.parents();
    const std::span<const math::Vec3> translations = pose.translations();
    const std::span<const math::Quat> rotations = pose.rotations();
    const std::span<const math::Vec3> scales = pose.scales();
    for (std::size_t i = 0; i < count; ++i) {
        const math::Transform local{translations[i], rotations[i], scales[i]};
        const JointIndex parent = parents[i];
        model[i] = parent == k_no_parent ? local : model[parent] * local;
    }
}

void to_model_matrices(const Skeleton& skeleton, const Pose& pose, std::span<math::Mat4> model) noexcept {
    const std::size_t count = skeleton.joint_count();
    BYTEE_ANIM_ASSERT(pose.joint_count() == count, "pose has {} joints, skeleton {}", pose.joint_count(), count);
    BYTEE_ANIM_ASSERT(model.size() == count, "model output has {} entries, skeleton {} joints", model.size(), count);
    const std::span<const JointIndex> parents = skeleton.parents();
    const std::span<const math::Vec3> translations = pose.translations();
    const std::span<const math::Quat> rotations = pose.rotations();
    const std::span<const math::Vec3> scales = pose.scales();
    for (std::size_t i = 0; i < count; ++i) {
        const math::Mat4 local = math::to_mat4(math::Transform{translations[i], rotations[i], scales[i]});
        const JointIndex parent = parents[i];
        model[i] = parent == k_no_parent ? local : model[parent] * local;
    }
}

} // namespace bytee::anim
