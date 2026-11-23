#pragma once

// Inverse kinematics solvers: change a pose's local rotations so joints reach model-space targets.
//
//   const anim::TwoBoneChain arm = *anim::find_two_bone_chain(skeleton, "hand");   // shoulder -> elbow -> hand
//   anim::to_model(skeleton, pose, model);
//   anim::solve_two_bone(skeleton, pose, model, arm, {.target = door_handle, .pole = elbow_hint});
//
// Targets are in model space (the space to_model computes: the skeleton's root space). Solvers are stateless, read
// `model` (current model transforms of `pose`) and update both `pose` and `model` for every joint they change and
// that joint's descendants, so solvers can run one after another. Stiffness is left as it is. No allocation.

#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>

#include <optional>
#include <span>
#include <string_view>

namespace bytee::anim {

// Three joints in a parent chain: root (shoulder / hip) -> mid (elbow / knee) -> end (hand / ankle).
struct TwoBoneChain {
    JointIndex root = 0;
    JointIndex mid = 0;
    JointIndex end = 0;
};

// The chain ending at `end_joint`: its parent and grandparent. ErrorCode::InvalidArgument for an unknown joint or one
// without two ancestors.
[[nodiscard]] Result<TwoBoneChain> find_two_bone_chain(const Skeleton& skeleton, std::string_view end_joint);

struct TwoBoneTarget {
    math::Vec3 target;              // where the end joint should be (model space)
    std::optional<math::Vec3> pole; // direction the mid joint bends toward (model space); default: its current side
    float weight = 1.0f;            // 0: the pose as it is, 1: the end at the target
    // Keep the end joint's model-space rotation (a foot stays flat, a hand keeps its grip) instead of letting it
    // follow the mid joint.
    bool keep_end_rotation = true;
    // With keep_end_rotation: the end's model rotation is additionally turned by this (e.g. to align a foot with a
    // slope).
    math::Quat end_rotation_offset;
};

// Bends `chain` so its end reaches the target (or gets as close as the bone lengths allow), with the mid joint on the
// pole's side. Root, mid and end must be a direct parent chain (asserted).
void solve_two_bone(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, const TwoBoneChain& chain,
                    const TwoBoneTarget& target) noexcept;

struct LookAtTarget {
    math::Vec3 target;                    // the point to look at (model space)
    math::Vec3 forward{0.0f, 0.0f, 1.0f}; // the joint's own (local) axis that should point at it
    float max_angle = math::k_half_pi;    // the joint turns at most this far from its animated direction (radians)
    float weight = 1.0f;
};

// Turns `joint` so its forward axis points at the target, limited by `max_angle` and scaled by `weight`.
void solve_look_at(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, JointIndex joint,
                   const LookAtTarget& target) noexcept;

// The local axis of `joint` that points along `model_direction` in the skeleton's rest pose (e.g. the character's
// facing direction): what LookAtTarget::forward should be for a joint whose axes are not aligned with the model.
[[nodiscard]] math::Vec3 rest_local_axis(const Skeleton& skeleton, JointIndex joint,
                                         math::Vec3 model_direction) noexcept;

// Moves `joint` by `offset` in model space (adjusting its local translation) and updates `model` for it and its
// descendants. Foot placement lowers the pelvis with it.
void translate_in_model(const Skeleton& skeleton, Pose& pose, std::span<math::Transform> model, JointIndex joint,
                        math::Vec3 offset) noexcept;

} // namespace bytee::anim
