#include "skeleton_lines.hpp"

namespace bytee::samples {

namespace {

// Linear RGB.
constexpr math::Vec4 k_limp{0.20f, 0.45f, 1.00f, 1.0f};
constexpr math::Vec4 k_stiff{1.00f, 0.55f, 0.10f, 1.0f};
constexpr math::Vec4 k_planted{0.20f, 0.95f, 0.30f, 1.0f};
constexpr math::Vec4 k_target{1.00f, 0.90f, 0.10f, 1.0f};

} // namespace

void add_skeleton_lines(const SkeletonLinesDesc& desc, std::vector<render::LineVertex>& lines) {
    for (anim::JointIndex joint = 0; joint < desc.skeleton.joint_count(); ++joint) {
        const anim::JointIndex parent = desc.skeleton.parent(joint);
        if (parent == anim::k_no_parent) {
            continue;
        }
        const bool planted = desc.contact_clip != nullptr && desc.contact_clip->in_contact(joint, desc.contact_time);
        const math::Vec4 color = planted ? k_planted : math::lerp(k_limp, k_stiff, desc.stiffness[joint]);
        lines.push_back({math::transform_point(desc.placed, desc.model[parent].columns[3].xyz()), color});
        lines.push_back({math::transform_point(desc.placed, desc.model[joint].columns[3].xyz()), color});
    }
}

void add_target_lines(math::Vec3 center, float arm, const math::Mat4& placed, std::vector<render::LineVertex>& lines) {
    for (const math::Vec3 axis : {math::axis::x, math::axis::y, math::axis::z}) {
        lines.push_back({math::transform_point(placed, center - axis * arm), k_target});
        lines.push_back({math::transform_point(placed, center + axis * arm), k_target});
    }
}

} // namespace bytee::samples
