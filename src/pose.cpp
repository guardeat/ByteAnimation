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
