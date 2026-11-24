// Death test cases for poses, skeletons, clips, contacts and the inertializer.

#include "cases.hpp"
#include "fixtures.hpp"

#include <bytee/anim/contacts.hpp>
#include <bytee/anim/inertializer.hpp>
#include <bytee/anim/pose.hpp>

#include <array>
#include <vector>

namespace anim = bytee::anim;

namespace bytee::tests::death {

// Evaluating a pose with another skeleton's joint count.
void pose_size_mismatch() {
    const anim::Skeleton small = chain_skeleton(1);
    const anim::Skeleton large = chain_skeleton(2);
    const anim::Pose pose{small};
    std::vector<math::Transform> model(large.joint_count());
    anim::to_model(large, pose, model);
}

void model_output_size_mismatch() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    const anim::Pose pose{skeleton};
    std::vector<math::Mat4> model(1);
    anim::to_model_matrices(skeleton, pose, model);
}

void blend_pose_size_mismatch() {
    const anim::Pose a{chain_skeleton(1)};
    const anim::Pose b{chain_skeleton(2)};
    anim::Pose out{chain_skeleton(1)};
    anim::blend_poses(a, b, 0.5f, {}, out);
}

void blend_mask_size_mismatch() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    const anim::Pose a{skeleton};
    anim::Pose out{skeleton};
    const std::array<float, 3> mask{1.0f, 1.0f, 1.0f};
    anim::blend_poses(a, a, 0.5f, mask, out);
}

void add_pose_delta_size_mismatch() {
    const anim::Pose base{chain_skeleton(2)};
    const anim::Pose reference{chain_skeleton(1)};
    anim::Pose out = base;
    anim::add_pose_delta(base, base, reference, 1.0f, {}, out);
}

// Asking for a joint past the last one.
void joint_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    static_cast<void>(skeleton.parent(1));
}

void subtree_end_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(3);
    static_cast<void>(skeleton.subtree_end(5));
}

// Sampling a clip into a pose of another skeleton.
void clip_pose_mismatch() {
    const anim::Skeleton small = chain_skeleton(1);
    const anim::Skeleton large = chain_skeleton(2);
    const anim::Clip clip = rest_clip(large, "walk");
    anim::Pose pose{small};
    clip.sample(0.0f, pose);
}

void clip_joint_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    const anim::Clip clip = rest_clip(skeleton, "walk");
    static_cast<void>(clip.sample_joint(4, 0.0f));
}

// Same joint count, other names: Clip::is_for fails on the fingerprint.
void find_feet_other_skeleton() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    const anim::Skeleton other = chain_skeleton(2, "bone");
    static_cast<void>(anim::find_feet(other, rest_clip(skeleton, "walk")));
}

void detect_contacts_other_skeleton() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    const anim::Skeleton other = chain_skeleton(2, "bone");
    const std::array<anim::JointIndex, 1> joints{1};
    static_cast<void>(anim::detect_contacts(other, rest_clip(skeleton, "run"), joints));
}

void inertializer_pose_mismatch() {
    anim::Inertializer inertia{chain_skeleton(2)};
    const anim::Pose pose{chain_skeleton(1)};
    inertia.transition(pose);
}

void inertializer_halflife_not_positive() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    anim::Inertializer inertia{skeleton};
    const anim::Pose pose{skeleton};
    inertia.transition(pose, -0.5f);
}

} // namespace bytee::tests::death
