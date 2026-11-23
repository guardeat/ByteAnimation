#include <bytee/anim/ik.hpp>

#include <algorithm>
#include <cmath>

namespace bytee::anim {

namespace {

void check_model(const Skeleton& skeleton, const Pose& pose, std::span<const math::Transform> model) noexcept {
    BYTEE_ANIM_ASSERT(pose.joint_count() == skeleton.joint_count(), "pose has {} joints, skeleton {}",
                      pose.joint_count(), skeleton.joint_count());
    BYTEE_ANIM_ASSERT(model.size() == skeleton.joint_count(), "model has {} entries, skeleton {} joints", model.size(),
                      skeleton.joint_count());
}

[[nodiscard]] math::Transform parent_model(const Skeleton& skeleton, std::span<const math::Transform> model,
                                           JointIndex joint) noexcept {
    const JointIndex parent = skeleton.parent(joint);
    return parent == k_no_parent ? math::Transform{} : model[parent];
}

// Recomputes the model transforms of `joint` and everything below it: one forward pass over its contiguous subtree.
void update_subtree(const Skeleton& skeleton, const Pose& pose, std::span<math::Transform> model,
                    JointIndex joint) noexcept {
    model[joint] = parent_model(skeleton, model, joint) * pose.local(joint);
    const std::size_t end = skeleton.subtree_end(joint);
    for (std::size_t i = std::size_t{joint} + 1; i < end; ++i) {
        const auto index = static_cast<JointIndex>(i);
        model[i] = model[skeleton.parent(index)] * pose.local(index);
    }
}

// Gives `joint` the model-space rotation `rotation` by setting its local rotation.
void set_model_rotation(const Skeleton& skeleton, Pose& pose, std::span<const math::Transform> model, JointIndex joint,
                        math::Quat rotation) noexcept {
    const math::Quat parent_rotation = parent_model(skeleton, model, joint).rotation;
    pose.rotations()[joint] = math::normalize(math::conjugate(parent_rotation) * rotation);
}

} // namespace

Result<TwoBoneChain> find_two_bone_chain(const Skeleton& skeleton, std::string_view end_joint) {
    const std::optional<JointIndex> end = skeleton.find_joint(end_joint);
    if (!end) {
        return make_error(ErrorCode::InvalidArgument, "two-bone chain: unknown joint '{}'", end_joint);
    }
    const JointIndex mid = skeleton.parent(*end);
    const JointIndex root = mid == k_no_parent ? k_no_parent : skeleton.parent(mid);
    if (root == k_no_parent) {
        return make_error(ErrorCode::InvalidArgument, "two-bone chain: joint '{}' has fewer than two ancestors",
                          end_joint);
    }
    return TwoBoneChain{root, mid, *end};
}

void solve_two_bone(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, const TwoBoneChain& chain,
                    const TwoBoneTarget& target) noexcept {
    check_model(skeleton, pose, model);
    BYTEE_ANIM_ASSERT(skeleton.parent(chain.end) == chain.mid && skeleton.parent(chain.mid) == chain.root,
                      "two-bone chain {} -> {} -> {} is not a direct parent chain", chain.root, chain.mid, chain.end);
    const float weight = math::saturate(target.weight);
    if (weight <= 0.0f) {
        return;
    }
    const math::Vec3 a = model[chain.root].translation;
    const math::Vec3 b = model[chain.mid].translation;
    const math::Vec3 c = model[chain.end].translation;
    const math::Quat end_rotation = target.end_rotation_offset * model[chain.end].rotation;
    const float upper = math::length(b - a);
    const float lower = math::length(c - b);
    if (upper <= 0.0f || lower <= 0.0f) {
        return; // a zero-length bone cannot bend
    }

    // The end's goal, by weight, kept within reach: a straight chain at most, the bones' difference at least.
    const math::Vec3 goal = math::lerp(c, target.target, weight);
    const math::Vec3 to_goal = goal - a;
    const float reach = math::clamp(math::length(to_goal), math::abs(upper - lower) + 1e-5f, upper + lower - 1e-5f);
    const math::Vec3 u = math::normalize_or(to_goal, math::normalize_or(c - a, math::axis::y));

    // The bend plane holds u and the pole (or the mid joint's current side); v is the in-plane direction toward it.
    const math::Vec3 hint = target.pole.value_or(b - a);
    math::Vec3 v = hint - u * math::dot(hint, u);
    v = math::normalize_or(v, math::perpendicular(u), 1e-6f * math::length(hint));

    // Law of cosines: the angle at the root between the goal direction and the upper bone.
    const float cosine =
        math::clamp((upper * upper + reach * reach - lower * lower) / (2.0f * upper * reach), -1.0f, 1.0f);
    const float sine = std::sqrt(std::max(0.0f, 1.0f - cosine * cosine));
    const math::Vec3 new_b = a + (u * cosine + v * sine) * upper;
    const math::Vec3 new_c = a + u * reach;

    // Rotate the root so the upper bone points at new_b, then the mid so the lower bone points at new_c.
    const math::Quat root_turn = math::from_to(math::normalize(b - a), math::normalize(new_b - a));
    const math::Quat root_rotation = root_turn * model[chain.root].rotation;
    set_model_rotation(skeleton, pose, model, chain.root, root_rotation);
    update_subtree(skeleton, pose, model, chain.root);

    const math::Vec3 lower_now = model[chain.end].translation - model[chain.mid].translation;
    const math::Quat mid_turn = math::from_to(math::normalize(lower_now), math::normalize(new_c - new_b));
    set_model_rotation(skeleton, pose, model, chain.mid, mid_turn * model[chain.mid].rotation);
    update_subtree(skeleton, pose, model, chain.mid);

    if (target.keep_end_rotation) {
        set_model_rotation(skeleton, pose, model, chain.end, end_rotation);
        update_subtree(skeleton, pose, model, chain.end);
    }
}

void solve_look_at(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, JointIndex joint,
                   const LookAtTarget& target) noexcept {
    check_model(skeleton, pose, model);
    const float weight = math::saturate(target.weight);
    const math::Vec3 to_target = target.target - model[joint].translation;
    if (weight <= 0.0f || math::length_squared(to_target) <= 0.0f || math::length_squared(target.forward) <= 0.0f) {
        return;
    }
    const math::Quat rotation = model[joint].rotation;
    const math::Vec3 forward = math::normalize(rotation * target.forward);
    math::Quat turn = math::from_to(forward, math::normalize(to_target));
    const float angle = math::angle_between(turn, math::Quat{});
    if (angle > target.max_angle && angle > 0.0f) {
        turn = math::slerp(math::Quat{}, turn, target.max_angle / angle);
    }
    turn = math::nlerp(math::Quat{}, turn, weight);
    set_model_rotation(skeleton, pose, model, joint, turn * rotation);
    update_subtree(skeleton, pose, model, joint);
}

math::Vec3 rest_local_axis(const Skeleton& skeleton, JointIndex joint, math::Vec3 model_direction) noexcept {
    BYTEE_ANIM_ASSERT(joint < skeleton.joint_count(), "joint {} out of range [0, {})", joint, skeleton.joint_count());
    math::Quat rotation;
    for (JointIndex current = joint; current != k_no_parent; current = skeleton.parent(current)) {
        rotation = skeleton.rest_pose()[current].rotation * rotation;
    }
    return math::normalize_or(math::conjugate(rotation) * model_direction, math::axis::z);
}

void translate_in_model(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, JointIndex joint,
                        math::Vec3 offset) noexcept {
    check_model(skeleton, pose, model);
    const math::Transform parent = parent_model(skeleton, model, joint);
    // Local translation is applied as parent.translation + parent.rotation * (parent.scale * local).
    const math::Vec3 local_offset = (math::conjugate(parent.rotation) * offset) / parent.scale;
    pose.translations()[joint] += local_offset;
    update_subtree(skeleton, pose, model, joint);
}

} // namespace bytee::anim
