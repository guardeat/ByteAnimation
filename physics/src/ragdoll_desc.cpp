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

// The child a joint's bone runs to: of the children at least `min_bone` away, the one that best continues the bone
// coming into the joint (the spine runs on to the neck, not to an arm; the forearm on to the hand, not to a twist
// helper); at the root, the one carrying the largest subtree (the spine rather than a leg). Without a child that far,
// the largest subtree's child (too short for a bone: the joint is skipped).
[[nodiscard]] std::optional<JointIndex> main_child(const Skeleton& skeleton, const std::vector<math::Transform>& model,
                                                   JointIndex joint, const std::vector<JointIndex>& children,
                                                   float min_bone) {
    const auto offset = [&](JointIndex child) { return model[child].translation - model[joint].translation; };
    const auto subtree_size = [&](JointIndex child) { return skeleton.subtree_end(child) - child; };
    const std::optional<math::Vec3> incoming =
        skeleton.is_root(joint) ? std::nullopt
                                : std::optional<math::Vec3>{math::normalize_or(
                                      model[joint].translation - model[skeleton.parent(joint)].translation, {})};
    std::optional<JointIndex> best;
    float best_score = -2.0f;
    for (const JointIndex child : children) {
        if (math::length(offset(child)) < min_bone) {
            continue;
        }
        const float score = incoming && math::length(*incoming) > 0.0f
                                ? math::dot(math::normalize(offset(child)), *incoming)
                                : static_cast<float>(subtree_size(child)); // root: no incoming direction
        if (!best || score > best_score) {
            best = child;
            best_score = score;
        }
    }
    if (best) {
        return best;
    }
    const auto largest = std::ranges::max_element(children, {}, subtree_size);
    return largest != children.end() ? std::optional<JointIndex>{*largest} : std::nullopt;
}

// A part's bone in model space (from its joint along the capsule).
[[nodiscard]] math::Vec3 bone_of(const RagdollPart& part, const std::vector<math::Transform>& model) {
    return model[part.joint].rotation * (part.to - part.from);
}

// The hinge of `part` (bending relative to `parent`): the bend plane is the rest pose's when the limb is bent there;
// a straight limb bends its end toward `toward`. Positive angles bend further, negative ones straighten.
[[nodiscard]] HingeLimits hinge_for(const RagdollPart& part, const RagdollPart& parent,
                                    const std::vector<math::Transform>& model, math::Vec3 toward,
                                    const RagdollOptions& options) {
    constexpr float k_min_rest_bend = 0.1f; // radians: below this a limb counts as straight
    const math::Vec3 upper = math::normalize_or(bone_of(parent, model), math::axis::y);
    const math::Vec3 lower = math::normalize_or(bone_of(part, model), math::axis::y);
    const float rest_bend = math::angle_between(upper, lower);
    const bool bent = rest_bend >= k_min_rest_bend;
    const math::Vec3 axis = bent ? math::normalize(math::cross(upper, lower))
                                 : math::normalize_or(math::cross(lower, toward), math::perpendicular(lower));
    const float bend_so_far = bent ? rest_bend : 0.0f;
    return {.axis = math::conjugate(model[part.joint].rotation) * axis,
            .min = -std::min(bend_so_far + options.hinge_extension, std::numbers::pi_v<float>),
            .max = std::max(options.hinge_bend - bend_so_far, 0.0f)};
}

// Limbs are chains of parts that start at a branching part and end at a leaf, at least three parts long (thigh, shin,
// foot; upper arm, forearm, hand; with or without a clavicle). The joint between the limb's two longest consecutive
// bones (knee, elbow) becomes a hinge. Limbs starting at the root part (legs) bend backward, others (arms) forward.
void add_hinges(RagdollDesc& desc, const std::vector<math::Transform>& model, const RagdollOptions& options) {
    std::vector<std::vector<std::size_t>> children(desc.parts.size());
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        if (desc.parts[i].parent) {
            children[*desc.parts[i].parent].push_back(i);
        }
    }
    const math::Vec3 forward = math::normalize_or(options.forward, math::axis::z);
    std::vector<std::size_t> chain;
    for (std::size_t start = 0; start < desc.parts.size(); ++start) {
        const std::optional<std::size_t> branch = desc.parts[start].parent;
        if (!branch || children[*branch].size() < 2) {
            continue;
        }
        chain.assign(1, start);
        while (children[chain.back()].size() == 1) {
            chain.push_back(children[chain.back()].front());
        }
        if (!children[chain.back()].empty() || chain.size() < 3) {
            continue; // ends in a branch (a spine) or too short to bend in the middle
        }
        const auto length = [&](std::size_t part) {
            return math::distance(desc.parts[part].from, desc.parts[part].to);
        };
        std::size_t hinge = 1;
        for (std::size_t i = 2; i + 1 < chain.size(); ++i) {
            if (length(chain[i - 1]) + length(chain[i]) > length(chain[hinge - 1]) + length(chain[hinge])) {
                hinge = i;
            }
        }
        RagdollPart& part = desc.parts[chain[hinge]];
        const math::Vec3 toward = *branch == 0 ? -forward : forward;
        part.limits = hinge_for(part, desc.parts[*part.parent], model, toward, options);
    }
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

    RagdollDesc desc{.skeleton_fingerprint = skeleton.fingerprint(),
                     .meters_per_unit = options.meters_per_unit,
                     .parts = {},
                     .motors = {},
                     .forward = math::normalize_or(options.forward, math::axis::z)};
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
        const std::optional<JointIndex> child = main_child(skeleton, model, joint, children[joint], min_bone);
        const math::Vec3 to_child = child ? model[*child].translation - model[joint].translation : math::Vec3{};
        const float length = math::length(to_child);
        if (child && length >= min_bone) {
            // A bone: from the joint to its main child.
            part.to = local_direction(joint, to_child);
        } else if (children[joint].empty() && parent && skeleton.parent(joint) == desc.parts[*parent].joint &&
                   bone_length[desc.parts[*parent].joint] >= min_bone) {
            // An end (head, hand, foot) right below a bone: half that bone's length, continuing its direction. (A leaf
            // below a skipped short bone — a twist helper's tip — follows its part.)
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
        part.limits = SwingTwistLimits{
            .swing = options.swing_limit, .twist_min = -options.twist_limit, .twist_max = options.twist_limit};
        part_of[joint] = desc.parts.size();
        desc.parts.push_back(part);
    }
    if (desc.parts.size() < 2) {
        return make_error(ErrorCode::InvalidData, "ragdoll: no bone is long enough for a body");
    }

    if (options.hinges) {
        add_hinges(desc, model, options);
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
