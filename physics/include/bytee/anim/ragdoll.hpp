#pragma once

// Ragdoll descriptions: a body per bone, joined by joint limits, generated from the skeleton. A PhysicalCharacter
// makes one from RagdollOptions; generate one yourself to edit it first (radii, masses, limits).
//
//   anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton, {.meters_per_unit = 0.01f});   // a cm rig
//   desc.parts[0].mass *= 1.5f;
//   auto character = anim::PhysicalCharacter::create(world, skeleton, desc, pose, placement);
//
// Joints without a part (short twist bones, root nodes above the pelvis, fingers below the minimum length) follow their
// nearest part with their animated local transforms.

#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

namespace bytee::anim {

// A ball joint (hips, shoulders, spine): the bone swings up to `swing` radians away from its rest direction and twists
// about it within [twist_min, twist_max].
struct SwingTwistLimits {
    float swing = math::radians(45.0f);
    float twist_min = math::radians(-25.0f);
    float twist_max = math::radians(25.0f);
};

// A hinge (knee, elbow): rotation about `axis` only (in the joint's rest frame), within [min, max] radians. 0 is the
// rest pose and positive angles bend, so min <= 0 <= max.
struct HingeLimits {
    math::Vec3 axis{1.0f, 0.0f, 0.0f};
    float min = math::radians(-5.0f);
    float max = math::radians(150.0f);
};

// How a part may rotate relative to its parent part (ignored for the root part).
using JointLimits = std::variant<SwingTwistLimits, HingeLimits>;

// One rigid body of a ragdoll: a capsule following a bone, in its joint's local frame (model units).
struct RagdollPart {
    JointIndex joint = 0;
    std::optional<std::size_t> parent; // the part this one hangs from (an earlier part); none for the root part
    math::Vec3 from;                   // capsule axis start and end, in the joint's rest frame
    math::Vec3 to;
    float radius = 0.0f;
    float mass = 1.0f; // kg
    JointLimits limits;
};

// Joint motors: a spring of `frequency` (Hz) at stiffness 1, with this damping ratio (1: critically
// damped). Springs are mass-independent: the same stiffness feels the same on any character.
struct RagdollMotors {
    float frequency = 20.0f;
    float damping = 1.0f;
};

struct RagdollDesc {
    std::uint64_t skeleton_fingerprint = 0;
    float meters_per_unit = 1.0f;
    std::vector<RagdollPart> parts; // parents first
    RagdollMotors motors;
    math::Vec3 forward{0.0f, 0.0f, 1.0f}; // the character's forward in its rest pose (model space)
};

struct RagdollOptions {
    float meters_per_unit = 1.0f; // model units to meters (0.01 for a rig in centimeters)
    float total_mass = 70.0f;     // kg, split between the parts by volume
    // Bones shorter than this fraction of the character's size get no part (twist bones, fingers).
    float min_bone_fraction = 0.04f;
    // Capsule radius: this fraction of the bone length, kept within [0.015, 0.07] of the character's size.
    float radius_fraction = 0.3f;
    float swing_limit = math::radians(45.0f);
    float twist_limit = math::radians(25.0f);
    // Knees and elbows become hinges bending up to hinge_bend from straight, and straightening hinge_extension past it.
    bool hinges = true;
    float hinge_bend = math::radians(150.0f);
    float hinge_extension = math::radians(5.0f);
    // The character's forward in its rest pose (model space): straight legs bend backward, straight arms forward.
    math::Vec3 forward{0.0f, 0.0f, 1.0f};
};

// A ragdoll for `skeleton` from its rest pose: the pelvis (the first joint with two or more children) becomes the root
// part; below it, every bone of at least the minimum length becomes a capsule from its joint to its main child (the
// child that best continues the bone); end joints (head, hands, feet) get a short capsule continuing their parent's
// bone.
// Limbs (chains of parts from a branching part to a leaf, three or more long) get a hinge between their two longest
// consecutive bones (knee, elbow); every other joint is a swing-twist joint.
// ErrorCode::InvalidData when the skeleton has no branching joint or no bone long enough.
[[nodiscard]] Result<RagdollDesc> make_ragdoll_desc(const Skeleton& skeleton, const RagdollOptions& options = {});

// Checks a desc (generated, then perhaps edited) for `skeleton`: its parts (one root first, parents before children and
// up the skeleton, one part per joint, finite capsules with a radius, positive masses, limits in range) and its
// settings. ErrorCode::InvalidArgument naming the part and the problem. PhysicalCharacter::create runs it.
[[nodiscard]] Result<void> validate_ragdoll_desc(const Skeleton& skeleton, const RagdollDesc& desc);

} // namespace bytee::anim
