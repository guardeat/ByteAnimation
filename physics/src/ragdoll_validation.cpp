#include <bytee/anim/ragdoll.hpp>

#include <cmath>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

namespace {

constexpr float k_pi = std::numbers::pi_v<float>;

[[nodiscard]] bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// What is wrong with `limits` (the ranges every physics engine accepts: swing within [0, pi], twist and hinge ranges
// containing the rest pose, 0, within [-pi, pi]), or nothing.
[[nodiscard]] std::optional<std::string_view> invalid_limits(const JointLimits& limits) noexcept {
    if (const auto* swing_twist = std::get_if<SwingTwistLimits>(&limits)) {
        const bool valid = swing_twist->swing >= 0.0f && swing_twist->swing <= k_pi &&
                           swing_twist->twist_min >= -k_pi && swing_twist->twist_min <= 0.0f &&
                           swing_twist->twist_max >= 0.0f && swing_twist->twist_max <= k_pi;
        return valid ? std::nullopt : std::optional<std::string_view>{"swing-twist limits outside their ranges"};
    }
    const HingeLimits& hinge = std::get<HingeLimits>(limits);
    if (!is_finite(hinge.axis) || math::length(hinge.axis) <= 1e-6f) {
        return "hinge axis is not a direction";
    }
    const bool valid = hinge.min >= -k_pi && hinge.min <= 0.0f && hinge.max >= 0.0f && hinge.max <= k_pi;
    return valid ? std::nullopt : std::optional<std::string_view>{"hinge limits outside [-pi, 0] / [0, pi]"};
}

// What is wrong with part `index` of a desc for `skeleton` (`seen`: the joints of the parts before it), or nothing.
[[nodiscard]] std::optional<std::string> invalid_part(const Skeleton& skeleton, const RagdollDesc& desc,
                                                      std::size_t index, const std::vector<bool>& seen) {
    const RagdollPart& part = desc.parts[index];
    if (part.joint >= skeleton.joint_count()) {
        return std::format("joint {} out of range [0, {})", part.joint, skeleton.joint_count());
    }
    if (seen[part.joint]) {
        return std::format("joint '{}' already has a part", skeleton.name(part.joint));
    }
    if (index == 0 && part.parent) {
        return std::string{"the first part is the root: it has no parent"};
    }
    if (index > 0 && !part.parent) {
        return std::string{"only the first part may be a root"};
    }
    if (part.parent && *part.parent >= index) {
        return std::string{"its parent part does not come before it"};
    }
    if (part.parent && !skeleton.is_ancestor(desc.parts[*part.parent].joint, part.joint)) {
        return std::format("its parent part's joint '{}' is not an ancestor of '{}'",
                           skeleton.name(desc.parts[*part.parent].joint), skeleton.name(part.joint));
    }
    if (!is_finite(part.from) || !is_finite(part.to) || !(part.radius > 0.0f) || !std::isfinite(part.radius)) {
        return std::string{"its capsule is not finite or has no radius"};
    }
    if (!(part.mass > 0.0f) || !std::isfinite(part.mass)) {
        return std::format("its mass {} is not positive", part.mass);
    }
    if (const std::optional<std::string_view> limits = invalid_limits(part.limits)) {
        return std::string{*limits};
    }
    return std::nullopt;
}

} // namespace

Result<void> validate_ragdoll_desc(const Skeleton& skeleton, const RagdollDesc& desc) {
    if (desc.skeleton_fingerprint != skeleton.fingerprint()) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll desc: made for another skeleton");
    }
    if (desc.parts.empty()) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll desc: no parts");
    }
    if (!(desc.meters_per_unit > 0.0f) || !std::isfinite(desc.meters_per_unit)) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll desc: meters_per_unit {} is not positive",
                          desc.meters_per_unit);
    }
    if (!(desc.motors.frequency >= 0.0f) || !(desc.motors.damping >= 0.0f) || !std::isfinite(desc.motors.frequency) ||
        !std::isfinite(desc.motors.damping)) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll desc: motor frequency and damping must be >= 0");
    }
    std::vector<bool> seen(skeleton.joint_count(), false);
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        if (const std::optional<std::string> problem = invalid_part(skeleton, desc, i, seen)) {
            return make_error(ErrorCode::InvalidArgument, "ragdoll desc: part {}: {}", i, *problem);
        }
        seen[desc.parts[i].joint] = true;
    }
    return {};
}

} // namespace bytee::anim
