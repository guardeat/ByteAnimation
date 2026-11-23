#include <bytee/anim/skeleton.hpp>

#include <algorithm>
#include <numeric>
#include <optional>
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

Result<Skeleton> SkeletonBuilder::build() const {
    const std::size_t count = joints_.size();
    if (count == 0) {
        return make_error(ErrorCode::InvalidData, "skeleton has no joints");
    }
    if (count > k_max_joints) {
        return make_error(ErrorCode::InvalidData, "skeleton has {} joints, more than the maximum of {}", count,
                          k_max_joints);
    }

    // Names -> description indices.
    std::unordered_map<std::string_view, std::size_t> by_name;
    by_name.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::string& name = joints_[i].name;
        if (name.empty()) {
            return make_error(ErrorCode::InvalidData, "joint {} has no name", i);
        }
        if (!by_name.emplace(name, i).second) {
            return make_error(ErrorCode::InvalidData, "duplicate joint name '{}'", name);
        }
    }

    // Children in order of addition, and the roots.
    std::vector<std::vector<std::size_t>> children(count);
    std::vector<std::size_t> roots;
    for (std::size_t i = 0; i < count; ++i) {
        const JointDesc& joint = joints_[i];
        if (joint.parent.empty()) {
            roots.push_back(i);
            continue;
        }
        const auto parent = by_name.find(joint.parent);
        if (parent == by_name.end()) {
            return make_error(ErrorCode::InvalidData, "joint '{}' has unknown parent '{}'", joint.name, joint.parent);
        }
        children[parent->second].push_back(i);
    }

    // Depth-first from each root: every joint comes after its parent. Joints on a cycle are never reached.
    std::vector<std::optional<std::size_t>> new_index(count); // empty until visited
    std::vector<std::size_t> order;
    order.reserve(count);
    std::vector<std::size_t> stack;
    for (const std::size_t root : roots) {
        stack.push_back(root);
        while (!stack.empty()) {
            const std::size_t joint = stack.back();
            stack.pop_back();
            new_index[joint] = order.size();
            order.push_back(joint);
            // Reversed, so the first child is visited first.
            stack.insert(stack.end(), children[joint].rbegin(), children[joint].rend());
        }
    }
    if (order.size() != count) {
        const auto unreached = std::ranges::find(new_index, std::optional<std::size_t>{});
        const std::size_t joint = static_cast<std::size_t>(unreached - new_index.begin());
        return make_error(ErrorCode::InvalidData, "joint '{}' is part of a parent cycle", joints_[joint].name);
    }

    std::vector<JointIndex> parents(count);
    std::vector<std::string> names(count);
    std::vector<math::Transform> rest_pose(count);
    for (std::size_t i = 0; i < count; ++i) {
        const JointDesc& joint = joints_[order[i]];
        parents[i] = joint.parent.empty() ? k_no_parent
                                          : static_cast<JointIndex>(*new_index[by_name.find(joint.parent)->second]);
        names[i] = joint.name;
        rest_pose[i] = joint.rest;
    }
    return Skeleton{std::move(parents), std::move(names), std::move(rest_pose)};
}

} // namespace bytee::anim
