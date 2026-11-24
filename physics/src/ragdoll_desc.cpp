#include <bytee/anim/ragdoll.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace bytee::anim {

namespace {

// The pelvis: walking down from the first root while joints have a single child (root and armature nodes), the first
// joint that branches (spine and legs).
[[nodiscard]] std::optional<JointIndex> find_pelvis(const Skeleton& skeleton,
                                                    const std::vector<std::vector<JointIndex>>& children) {
    for (JointIndex joint = 0; joint < skeleton.joint_count();) {
        if (children[joint].size() >= 2) {
            return joint;
        }
        if (children[joint].empty()) {
            return std::nullopt;
        }
        joint = children[joint].front();
    }
    return std::nullopt;
}

// The child that continues the bone: the one carrying the largest subtree (the spine rather than a leg, the
// forearm rather than a twist helper).
[[nodiscard]] std::optional<JointIndex> main_child(const Skeleton& skeleton, const std::vector<JointIndex>& children) {
    std::optional<JointIndex> best;
    std::size_t best_size = 0;
    for (const JointIndex child : children) {
        const std::size_t size = skeleton.subtree_end(child) - child;
        if (size > best_size) {
            best = child;
            best_size = size;
        }
    }
    return best;
}

} // namespace

Result<RagdollDesc> make_ragdoll_desc(const Skeleton& skeleton, const RagdollOptions& options) {
    const std::size_t count = skeleton.joint_count();
    std::vector<math::Transform> model(count);
    to_model(skeleton, Pose{skeleton}, model);
    std::vector<std::vector<JointIndex>> children(count);
    for (JointIndex joint = 0; joint < count; ++joint) {
        if (skeleton.parent(joint) != k_no_parent) {
            children[skeleton.parent(joint)].push_back(joint);
        }
    }
    const std::optional<JointIndex> pelvis = find_pelvis(skeleton, children);
    if (!pelvis) {
        return make_error(ErrorCode::InvalidData, "ragdoll: the skeleton has no branching joint (no pelvis)");
    }

    math::Vec3 low{1e30f, 1e30f, 1e30f};
    math::Vec3 high = -low;
    for (const math::Transform& joint : model) {
        low = math::min(low, joint.translation);
        high = math::max(high, joint.translation);
    }
    const float size = math::length(high - low);
    const float min_bone = options.min_bone_fraction * size;

    RagdollDesc desc{.skeleton_fingerprint = skeleton.fingerprint(), .meters_per_unit = options.meters_per_unit};
    std::vector<std::optional<std::size_t>> part_of(count); // the part of each joint (its own)
    std::vector<float> bone_length(count, 0.0f);
    const auto local_direction = [&](JointIndex joint, math::Vec3 model_direction) {
        return math::conjugate(model[joint].rotation) * model_direction;
    };

    for (JointIndex joint = *pelvis; joint < skeleton.subtree_end(*pelvis); ++joint) {
        // The nearest ancestor with a part (inside the pelvis' subtree).
        std::optional<std::size_t> parent;
        for (JointIndex up = joint; up != *pelvis && !parent;) {
            up = skeleton.parent(up);
            parent = part_of[up];
        }
        if (joint != *pelvis && !parent) {
            continue; // below a joint that was skipped without any part above it (cannot happen below the pelvis)
        }

        RagdollPart part{.joint = joint, .parent = parent};
        const std::optional<JointIndex> child = main_child(skeleton, children[joint]);
        const math::Vec3 to_child = child ? model[*child].translation - model[joint].translation : math::Vec3{};
        const float length = math::length(to_child);
        if (child && length >= min_bone) {
            // A bone: from the joint to its main child.
            part.to = local_direction(joint, to_child);
        } else if (children[joint].empty() && parent && bone_length[desc.parts[*parent].joint] >= min_bone) {
            // An end (head, hand, foot): half its parent bone's length, continuing that bone's direction.
            const JointIndex parent_joint = desc.parts[*parent].joint;
            const math::Vec3 direction =
                math::normalize_or(model[joint].translation - model[parent_joint].translation, math::axis::y);
            part.to = local_direction(joint, direction * (0.5f * bone_length[parent_joint]));
        } else if (joint == *pelvis) {
            part.to = local_direction(joint, math::axis::y * min_bone); // a pelvis without a long bone: a small one
        } else {
            continue; // a short bone (twist helper, finger): it follows its parent part
        }
        const float part_length = math::length(part.to);
        bone_length[joint] = part_length;
        part.radius = std::clamp(options.radius_fraction * part_length, 0.015f * size, 0.07f * size);
        part.swing_limit = options.swing_limit;
        part.twist_min = -options.twist_limit;
        part.twist_max = options.twist_limit;
        part_of[joint] = desc.parts.size();
        desc.parts.push_back(part);
    }
    if (desc.parts.size() < 2) {
        return make_error(ErrorCode::InvalidData, "ragdoll: no bone is long enough for a body");
    }

    // Mass by capsule volume.
    float volume_total = 0.0f;
    std::vector<float> volumes;
    volumes.reserve(desc.parts.size());
    for (const RagdollPart& part : desc.parts) {
        const float r = part.radius;
        const float volume = std::numbers::pi_v<float> * r * r * (math::distance(part.from, part.to) + 4.0f / 3.0f * r);
        volumes.push_back(volume);
        volume_total += volume;
    }
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        desc.parts[i].mass = options.total_mass * volumes[i] / volume_total;
    }
    return desc;
}

} // namespace bytee::anim
