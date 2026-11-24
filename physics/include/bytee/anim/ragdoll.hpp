#pragma once

// Ragdolls: a body per bone, joined by joint limits, generated from the skeleton.
//
//   const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton, {.meters_per_unit = 0.01f});   // a cm rig
//   anim::Ragdoll ragdoll = *world.create_ragdoll(skeleton, desc, placement, character.pose());
//   ragdoll.add_impulse(head, {0.0f, 0.0f, -30.0f});
//   // every frame:
//   ragdoll.drive(character.pose(), placement);   // motors pull toward the animation, as hard as its stiffness says
//   world.step(dt);
//   ragdoll.read_pose(pose, placement);   // the simulated pose, ready for skinning
//
// To show each joint between the simulation and the animation by its stiffness (hiding motor lag where the pose is
// held): blend_poses(simulated, animated, 1.0f, animated.stiffness(), out).
//
// A desc is plain data (edit it before creating ragdolls: radii, masses, limits). Joints without a part (short twist
// bones, root nodes above the pelvis, fingers below the minimum length) follow their nearest part with their animated
// local transforms.

#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

namespace bytee::anim {

class PhysicsWorld;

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

// Joint motors (Ragdoll::drive): a spring of `frequency` (Hz) at stiffness 1, with this damping ratio (1: critically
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
// child with the largest subtree); end joints (head, hands, feet) get a short capsule continuing their parent's bone.
// Limbs (chains of parts from a branching part to a leaf, three or more long) get a hinge between their two longest
// consecutive bones (knee, elbow); every other joint is a swing-twist joint.
// ErrorCode::InvalidData when the skeleton has no branching joint or no bone long enough.
[[nodiscard]] Result<RagdollDesc> make_ragdoll_desc(const Skeleton& skeleton, const RagdollOptions& options = {});

// Checks a desc (generated, then perhaps edited) for `skeleton`: its parts (one root first, parents before children and
// up the skeleton, one part per joint, finite capsules with a radius, positive masses, limits in range) and its
// settings. ErrorCode::InvalidArgument naming the part and the problem. create_ragdoll runs it.
[[nodiscard]] Result<void> validate_ragdoll_desc(const Skeleton& skeleton, const RagdollDesc& desc);

namespace detail {
struct RagdollImpl;
} // namespace detail

class Ragdoll {
private:
    std::unique_ptr<detail::RagdollImpl> impl_;

public:
    Ragdoll(Ragdoll&&) noexcept;
    Ragdoll& operator=(Ragdoll&&) noexcept;
    // Removes the bodies from the world.
    ~Ragdoll();

    [[nodiscard]] std::size_t part_count() const noexcept;
    // The joint of a part (part 0 is the root part).
    [[nodiscard]] JointIndex part_joint(std::size_t part) const noexcept;
    // Total mass of the parts (kg) and the desc's scale (model units to meters).
    [[nodiscard]] float mass() const noexcept;
    [[nodiscard]] float meters_per_unit() const noexcept;
    // The part a joint's body is (the joint itself, or its nearest ancestor with a part); none above the pelvis.
    [[nodiscard]] std::optional<std::size_t> part_of(JointIndex joint) const noexcept;

    // Teleports every part to `pose` placed at `placement` and stops all motion.
    void set_pose(const Pose& pose, const math::Transform& placement) noexcept;

    // The simulated pose as seen from `placement` (usually the placement given at creation): parts give their joints'
    // transforms, other joints keep the local transforms `pose` already holds (so pass the animated pose in). No
    // allocation.
    void read_pose(Pose& pose, const math::Transform& placement) const noexcept;

    // Powered ragdoll: pulls every part toward `target` placed at `placement`, as hard as the target's stiffness says.
    // Each part's joint motor drives the part's rotation relative to its parent part toward the target's; the root
    // part (no joint above it) is anchored to the world by six motors pulling it toward its target transform. Motors
    // are springs of frequency stiffness * desc.motors.frequency, solved with the joints (stiffness 0 turns them off:
    // a limp joint, a free root). Call once per frame before PhysicsWorld::step; never calling it leaves the ragdoll
    // limp. No allocation.
    void drive(const Pose& target, const math::Transform& placement) noexcept;

    // An impulse (N·s, world space) at the joint's part, e.g. a hit.
    void add_impulse(JointIndex joint, math::Vec3 impulse) noexcept;
    // Sets every part's velocity (m/s), e.g. the character's velocity when it falls.
    void set_velocity(math::Vec3 velocity) noexcept;

    // The linear speed of the fastest part (m/s).
    [[nodiscard]] float max_speed() const noexcept;
    // True while any part is still moving (not asleep).
    [[nodiscard]] bool is_active() const noexcept;

private:
    friend class PhysicsWorld;
    explicit Ragdoll(std::unique_ptr<detail::RagdollImpl> impl) noexcept;
};

} // namespace bytee::anim
