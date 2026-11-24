#pragma once

// Skeleton: an immutable joint hierarchy (names, parents, rest pose), shared by every character that uses it.
//
//   anim::SkeletonBuilder builder;
//   builder.add({.name = "hips", .rest = {.translation = {0, 1, 0}}})
//          .add({.name = "spine", .parent = "hips", .rest = {.translation = {0, 0.2f, 0}}});
//   anim::Result<anim::Skeleton> skeleton = builder.build();
//
// Joints are stored parents first (`parent(i) < i` for every non-root joint), so local -> model is one forward pass.

#include <bytee/anim/config.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

using JointIndex = std::uint16_t;

// The parent of root joints.
inline constexpr JointIndex k_no_parent = 0xFFFF;
// Indices 0 .. k_max_joints - 1 are valid; k_no_parent is reserved.
inline constexpr std::size_t k_max_joints = 0xFFFF;

struct JointDesc {
    std::string name;     // unique, not empty
    std::string parent;   // name of the parent joint; empty for a root
    math::Transform rest; // local rest transform (relative to the parent)
};

class Skeleton {
private:
    std::vector<JointIndex> parents_;
    std::vector<std::string> names_;
    std::vector<math::Transform> rest_pose_;
    std::vector<JointIndex> by_name_;         // joint indices sorted by name, for find_joint
    std::vector<std::uint32_t> subtree_ends_; // one past the last joint below each joint (subtrees are contiguous)
    std::uint64_t fingerprint_ = 0;

public:
    // An empty skeleton (no joints); real ones come from SkeletonBuilder::build().
    Skeleton() = default;

    [[nodiscard]] std::size_t joint_count() const noexcept { return parents_.size(); }

    // The parent of `joint` (< joint), or k_no_parent for roots.
    [[nodiscard]] JointIndex parent(JointIndex joint) const noexcept {
        BYTEE_ANIM_ASSERT(joint < parents_.size(), "joint {} out of range [0, {})", joint, parents_.size());
        return parents_[joint];
    }
    [[nodiscard]] bool is_root(JointIndex joint) const noexcept { return parent(joint) == k_no_parent; }

    [[nodiscard]] std::string_view name(JointIndex joint) const noexcept {
        BYTEE_ANIM_ASSERT(joint < names_.size(), "joint {} out of range [0, {})", joint, names_.size());
        return names_[joint];
    }

    // The joint named `name`, if any. No allocation (binary search).
    [[nodiscard]] std::optional<JointIndex> find_joint(std::string_view name) const noexcept;

    // True when `ancestor` is `joint` itself or above it in the hierarchy.
    [[nodiscard]] bool is_ancestor(JointIndex ancestor, JointIndex joint) const noexcept;

    // Joints are stored depth-first, so `joint` and everything below it are the contiguous range
    // [joint, subtree_end(joint)): updating a subtree is one loop, with no ancestry checks.
    [[nodiscard]] std::size_t subtree_end(JointIndex joint) const noexcept {
        BYTEE_ANIM_ASSERT(joint < subtree_ends_.size(), "joint {} out of range [0, {})", joint, subtree_ends_.size());
        return subtree_ends_[joint];
    }

    // A hash of the joint names and hierarchy (not the rest pose): clips and files built for this skeleton carry it,
    // so a mismatch is detected when loading.
    [[nodiscard]] std::uint64_t fingerprint() const noexcept { return fingerprint_; }

    [[nodiscard]] std::span<const JointIndex> parents() const noexcept { return parents_; }
    [[nodiscard]] std::span<const math::Transform> rest_pose() const noexcept { return rest_pose_; }

private:
    friend class SkeletonBuilder;
    Skeleton(std::vector<JointIndex> parents, std::vector<std::string> names, std::vector<math::Transform> rest_pose);
};

// Collects joint descriptions in any order and validates them into a Skeleton.
class SkeletonBuilder {
private:
    std::vector<JointDesc> joints_;

public:
    SkeletonBuilder& add(JointDesc joint);

    [[nodiscard]] std::size_t size() const noexcept { return joints_.size(); }

    // The skeleton, sorted parents first (depth-first; siblings and roots keep their order of addition).
    // ErrorCode::InvalidData for: no joints, more than k_max_joints, empty or duplicate names, invalid rest transforms
    // (not finite, zero rotation), unknown parents, cycles. Rest rotations are normalized.
    [[nodiscard]] Result<Skeleton> build() const;
};

} // namespace bytee::anim
