#pragma once

// Facts about a character model guessed from its skeleton, for samples that load arbitrary glTF characters.

#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>

#include <optional>
#include <span>
#include <string_view>

namespace bytee::samples {

namespace math = bytee::math;

// The first joint whose name contains `part`, ignoring case.
[[nodiscard]] std::optional<anim::JointIndex> joint_containing(const anim::Skeleton& skeleton, std::string_view part);

// The joint that looks: the first one named like a head, or like a neck for models without one.
[[nodiscard]] std::optional<anim::JointIndex> head_joint(const anim::Skeleton& skeleton);

// The model's forward in its rest pose (`rest`: model-space joints), estimated from the skeleton: a head well in front
// of the body (quadrupeds) points forward; otherwise (bipeds) the toes do — the ground-level leaf joints, from their
// parents. Models that use neither get +Z, the usual glTF forward. `size` is the model's height.
[[nodiscard]] math::Vec3 estimate_facing(const anim::Skeleton& skeleton, std::span<const math::Transform> rest,
                                         std::optional<anim::JointIndex> head, float size);

} // namespace bytee::samples
