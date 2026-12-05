#pragma once

// Internal: one character's ragdoll in a BytePhysics world — an articulation, and the math between the skeleton's
// poses (model units, local transforms) and the articulation's parts (world meters). PhysicalCharacter's engine room;
// not part of the public API.

#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/physics/world.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace bytee::anim::detail {

class Ragdoll {
private:
    struct Part {
        JointIndex joint = 0;
        std::optional<std::size_t> parent;
    };

    physics::World* world_;
    physics::ArticulationId articulation_; // invalid once moved from
    const Skeleton* skeleton_;
    float meters_per_unit_ = 1.0f;
    float mass_ = 0.0f; // kg, all parts
    math::Vec3 forward_;
    std::vector<Part> parts_;
    std::vector<std::optional<std::size_t>> part_of_joint_; // per joint: its part or its nearest ancestor's
    // Scratch, sized once: model transforms, the bodies' world transforms, the motors' targets.
    mutable std::vector<math::Transform> model_;
    mutable std::vector<math::Transform> bodies_;
    std::vector<physics::PartDrive> drives_;

public:
    // A ragdoll built from `desc` (validated) for `skeleton` (which outlives it) in `world` (likewise), its parts on
    // `layer` and placed at `pose` with model space at `placement` (meters; the desc's meters_per_unit scales model
    // units).
    [[nodiscard]] static Result<Ragdoll> create(physics::World& world, const Skeleton& skeleton,
                                                const RagdollDesc& desc, const math::Transform& placement,
                                                const Pose& pose, physics::Layer layer = {});

    Ragdoll(Ragdoll&& other) noexcept;
    Ragdoll& operator=(Ragdoll&& other) noexcept;
    Ragdoll(const Ragdoll&) = delete;
    Ragdoll& operator=(const Ragdoll&) = delete;
    ~Ragdoll(); // removes it from the world

    [[nodiscard]] std::size_t part_count() const noexcept { return parts_.size(); }
    // The joint of a part (part 0 is the root part).
    [[nodiscard]] JointIndex part_joint(std::size_t part) const noexcept;
    // The part a joint's body is (the joint itself, or its nearest ancestor with a part); none above the pelvis.
    [[nodiscard]] std::optional<std::size_t> part_of(JointIndex joint) const noexcept;
    [[nodiscard]] float mass() const noexcept { return mass_; }
    [[nodiscard]] float meters_per_unit() const noexcept { return meters_per_unit_; }
    [[nodiscard]] math::Vec3 forward() const noexcept { return forward_; }
    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    // Places every part at `pose` (model space at `placement`) and stops all motion.
    void set_pose(const Pose& pose, const math::Transform& placement) noexcept;
    // The simulated pose seen from `placement`: parts give their joints' transforms; other joints keep the local
    // transforms `pose` already holds (pass the animated pose in). No allocation.
    void read_pose(Pose& pose, const math::Transform& placement) const noexcept;
    // Pulls every part toward `target` placed at `placement`, as hard as the target's stiffness says: each part's
    // joint motor toward its rotation relative to its parent part, the root part's anchor toward its world transform.
    // Call once per frame before the world steps; never calling it leaves the ragdoll limp. No allocation.
    void drive(const Pose& target, const math::Transform& placement) noexcept;
    // An impulse (N·s, world space) at the joint's part; nothing for joints above the pelvis.
    void add_impulse(JointIndex joint, math::Vec3 impulse) noexcept;

    [[nodiscard]] float max_speed() const noexcept { return world_->max_speed(articulation_); }
    [[nodiscard]] bool is_asleep() const noexcept { return world_->is_asleep(articulation_); }
    // The articulation in the world (its parts' bodies are what contact events and queries name).
    [[nodiscard]] physics::ArticulationId articulation() const noexcept { return articulation_; }

private:
    Ragdoll(physics::World& world, const Skeleton& skeleton, const RagdollDesc& desc);
    // Model space at `placement` -> world meters (the desc's scale).
    [[nodiscard]] math::Transform world_from_model(const math::Transform& placement) const noexcept;
};

} // namespace bytee::anim::detail
