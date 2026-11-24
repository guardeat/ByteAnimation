#include "validation.hpp"

#include <bytee/anim/skeleton.hpp>

#include <algorithm>
#include <numeric>
#include <optional>
#include <span>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace bytee::anim {

Skeleton::Skeleton(std::vector<JointIndex> parents, std::vector<std::string> names,
                   std::vector<math::Transform> rest_pose)
    : parents_(std::move(parents))
    , names_(std::move(names))
    , rest_pose_(std::move(rest_pose))
    , by_name_(parents_.size())
    , subtree_ends_(parents_.size()) {
    std::iota(by_name_.begin(), by_name_.end(), JointIndex{0});
    std::ranges::sort(by_name_, [this](JointIndex a, JointIndex b) { return names_[a] < names_[b]; });

    // FNV-1a over each joint's name, a separator and its parent index.
    std::uint64_t hash = 0xcbf29ce484222325ull;
    const auto mix = [&hash](unsigned char byte) {
        hash ^= byte;
        hash *= 0x100000001b3ull;
    };
    for (std::size_t i = 0; i < parents_.size(); ++i) {
        for (const char c : names_[i]) {
            mix(static_cast<unsigned char>(c));
        }
        mix(0);
        mix(static_cast<unsigned char>(parents_[i] & 0xFF));
        mix(static_cast<unsigned char>(parents_[i] >> 8));
    }
    fingerprint_ = hash;

    // Depth-first order: a joint's subtree ends where the next joint outside it begins. Walking backwards, each joint
    // extends its parent's subtree to at least its own end.
    for (std::size_t i = parents_.size(); i-- > 0;) {
        subtree_ends_[i] = std::max<std::uint32_t>(subtree_ends_[i], static_cast<std::uint32_t>(i + 1));
        if (parents_[i] != k_no_parent) {
            subtree_ends_[parents_[i]] = std::max(subtree_ends_[parents_[i]], subtree_ends_[i]);
        }
    }
}

std::optional<JointIndex> Skeleton::find_joint(std::string_view name) const noexcept {
    const auto found = std::ranges::lower_bound(by_name_, name, std::less{},
                                                [this](JointIndex joint) { return std::string_view{names_[joint]}; });
    if (found == by_name_.end() || names_[*found] != name) {
        return std::nullopt;
    }
    return *found;
}

bool Skeleton::is_ancestor(JointIndex ancestor, JointIndex joint) const noexcept {
    BYTEE_ANIM_ASSERT(ancestor < parents_.size(), "joint {} out of range [0, {})", ancestor, parents_.size());
    BYTEE_ANIM_ASSERT(joint < parents_.size(), "joint {} out of range [0, {})", joint, parents_.size());
    return joint >= ancestor && joint < subtree_ends_[ancestor];
}

SkeletonBuilder& SkeletonBuilder::add(JointDesc joint) {
    joints_.push_back(std::move(joint));
    return *this;
}

namespace {

// Description index of every joint by name; every joint named once, with a valid rest transform.
Result<std::unordered_map<std::string_view, std::size_t>> index_joints(std::span<const JointDesc> joints) {
    if (joints.empty()) {
        return make_error(ErrorCode::InvalidData, "skeleton has no joints");
    }
    if (joints.size() > k_max_joints) {
        return make_error(ErrorCode::InvalidData, "skeleton has {} joints, more than the maximum of {}", joints.size(),
                          k_max_joints);
    }
    std::unordered_map<std::string_view, std::size_t> by_name;
    by_name.reserve(joints.size());
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const JointDesc& joint = joints[i];
        if (joint.name.empty()) {
            return make_error(ErrorCode::InvalidData, "joint {} has no name", i);
        }
        if (!by_name.emplace(joint.name, i).second) {
            return make_error(ErrorCode::InvalidData, "duplicate joint name '{}'", joint.name);
        }
        if (!detail::is_valid_rest(joint.rest)) {
            return make_error(ErrorCode::InvalidData,
                              "joint '{}' has an invalid rest transform (not finite, or a zero "
                              "rotation)",
                              joint.name);
        }
    }
    return by_name;
}

// Each joint's children in order of addition, and the roots.
struct Hierarchy {
    std::vector<std::vector<std::size_t>> children;
    std::vector<std::size_t> roots;
};

Result<Hierarchy> hierarchy_of(std::span<const JointDesc> joints,
                               const std::unordered_map<std::string_view, std::size_t>& by_name) {
    Hierarchy hierarchy{.children = std::vector<std::vector<std::size_t>>(joints.size()), .roots = {}};
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const JointDesc& joint = joints[i];
        if (joint.parent.empty()) {
            hierarchy.roots.push_back(i);
            continue;
        }
        const auto parent = by_name.find(joint.parent);
        if (parent == by_name.end()) {
            return make_error(ErrorCode::InvalidData, "joint '{}' has unknown parent '{}'", joint.name, joint.parent);
        }
        hierarchy.children[parent->second].push_back(i);
    }
    return hierarchy;
}

// Description indices depth-first from each root (every joint after its parent; siblings in order of addition).
// Joints on a parent cycle are never reached.
Result<std::vector<std::size_t>> depth_first(std::span<const JointDesc> joints, const Hierarchy& hierarchy) {
    std::vector<bool> reached(joints.size(), false);
    std::vector<std::size_t> order;
    order.reserve(joints.size());
    std::vector<std::size_t> stack;
    for (const std::size_t root : hierarchy.roots) {
        stack.push_back(root);
        while (!stack.empty()) {
            const std::size_t joint = stack.back();
            stack.pop_back();
            reached[joint] = true;
            order.push_back(joint);
            const std::vector<std::size_t>& children = hierarchy.children[joint];
            stack.insert(stack.end(), children.rbegin(), children.rend()); // reversed: the first child comes first
        }
    }
    if (order.size() != joints.size()) {
        const auto unreached = static_cast<std::size_t>(std::ranges::find(reached, false) - reached.begin());
        return make_error(ErrorCode::InvalidData, "joint '{}' is part of a parent cycle", joints[unreached].name);
    }
    return order;
}

} // namespace

Result<Skeleton> SkeletonBuilder::build() const {
    const Result<std::unordered_map<std::string_view, std::size_t>> by_name = index_joints(joints_);
    if (!by_name) {
        return std::unexpected{by_name.error()};
    }
    const Result<Hierarchy> hierarchy = hierarchy_of(joints_, *by_name);
    if (!hierarchy) {
        return std::unexpected{hierarchy.error()};
    }
    const Result<std::vector<std::size_t>> order = depth_first(joints_, *hierarchy);
    if (!order) {
        return std::unexpected{order.error()};
    }

    const std::size_t count = joints_.size();
    std::vector<std::size_t> new_index(count);
    for (std::size_t i = 0; i < count; ++i) {
        new_index[(*order)[i]] = i;
    }
    std::vector<JointIndex> parents(count);
    std::vector<std::string> names(count);
    std::vector<math::Transform> rest_pose(count);
    for (std::size_t i = 0; i < count; ++i) {
        const JointDesc& joint = joints_[(*order)[i]];
        parents[i] = joint.parent.empty() ? k_no_parent
                                          : static_cast<JointIndex>(new_index[by_name->find(joint.parent)->second]);
        names[i] = joint.name;
        rest_pose[i] = {joint.rest.translation, math::normalize(joint.rest.rotation), joint.rest.scale};
    }
    return Skeleton{std::move(parents), std::move(names), std::move(rest_pose)};
}

} // namespace bytee::anim
