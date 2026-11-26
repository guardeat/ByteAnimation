#include <bytee/samples/model_info.hpp>

#include <algorithm>
#include <cctype>
#include <string>
#include <vector>

namespace bytee::samples {

std::optional<anim::JointIndex> joint_containing(const anim::Skeleton& skeleton, std::string_view part) {
    const auto lower = [](std::string_view text) {
        std::string result{text};
        std::ranges::transform(result, result.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return result;
    };
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        if (lower(skeleton.name(joint)).find(part) != std::string::npos) {
            return joint;
        }
    }
    return std::nullopt;
}

std::optional<anim::JointIndex> head_joint(const anim::Skeleton& skeleton) {
    const std::optional<anim::JointIndex> head = joint_containing(skeleton, "head");
    return head ? head : joint_containing(skeleton, "neck");
}

math::Vec3 estimate_facing(const anim::Skeleton& skeleton, std::span<const math::Transform> rest,
                           std::optional<anim::JointIndex> head, float size) {
    math::Vec3 centroid;
    float ground = 1e30f;
    for (const math::Transform& joint : rest) {
        centroid += joint.translation / static_cast<float>(rest.size());
        ground = std::min(ground, joint.translation.y);
    }
    if (head) {
        const math::Vec3 ahead = rest[*head].translation - centroid;
        if (math::length(math::Vec2{ahead.x, ahead.z}) > 0.25f * size) {
            return math::normalize(math::Vec3{ahead.x, 0.0f, ahead.z});
        }
    }
    std::vector<bool> has_child(skeleton.joint_count(), false);
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        if (skeleton.parent(joint) != anim::k_no_parent) {
            has_child[skeleton.parent(joint)] = true;
        }
    }
    math::Vec3 toes;
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const anim::JointIndex parent = skeleton.parent(joint);
        if (!has_child[joint] && parent != anim::k_no_parent && rest[joint].translation.y - ground < 0.1f * size) {
            const math::Vec3 toe = rest[joint].translation - rest[parent].translation;
            toes += math::Vec3{toe.x, 0.0f, toe.z};
        }
    }
    return math::normalize_or(toes, math::axis::z, 1e-3f * size);
}

} // namespace bytee::samples
