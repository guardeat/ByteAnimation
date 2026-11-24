#pragma once

// Private: what PhysicsWorld and Ragdoll hold behind their pointers.

#include "jolt.hpp"

#include <bytee/anim/physics_world.hpp>
#include <bytee/anim/ragdoll.hpp>

#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <optional>
#include <variant>
#include <vector>

namespace bytee::anim::detail {

struct PhysicsWorldImpl {
    JoltRuntime runtime; // first: Jolt is initialized before the members below and released after them
    BroadPhaseLayers broad_phase_layers;
    ObjectVsBroadPhaseFilter object_vs_broad_phase;
    ObjectPairFilter object_pairs;
    JPH::TempAllocatorImpl temp_allocator{16 * 1024 * 1024};
    JPH::JobSystemSingleThreaded job_system{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    float time_step = 1.0f / 60.0f;
    float leftover = 0.0f;                       // simulated time owed to the next step() call
    JPH::CollisionGroup::GroupID next_group = 0; // each ragdoll filters its own parent / child pairs
};

// A root part's drive: a six-axis constraint to the fixed world whose motors pull the root toward its target. The
// constraint frame is the root joint's world transform at creation, so targets are offsets from it.
struct RootAnchor {
    JPH::Ref<JPH::SixDOFConstraint> constraint;
    math::Vec3 origin;
    math::Quat rotation;
};

// What drives a part toward its target: the root anchor for a root part (it has no joint above it), otherwise the
// constraint its joint limits made (owned by the Jolt ragdoll).
using PartMotor = std::variant<RootAnchor, JPH::SwingTwistConstraint*, JPH::HingeConstraint*>;

struct RagdollPartState {
    JointIndex joint = 0;
    std::optional<std::size_t> parent;
    PartMotor motor;
};

struct RagdollImpl {
    PhysicsWorldImpl* world = nullptr;
    const Skeleton* skeleton = nullptr;
    float meters_per_unit = 1.0f;
    float mass = 0.0f; // kg, all parts
    float motor_frequency = 20.0f;
    float motor_damping = 1.0f;
    JPH::Ref<JPH::RagdollSettings> settings;
    JPH::Ref<JPH::Ragdoll> ragdoll;
    std::vector<std::optional<std::size_t>> part_of_joint; // per skeleton joint: its part or its nearest ancestor's
    std::vector<RagdollPartState> parts;
    // Scratch for set_pose / read_pose (sized once).
    mutable std::vector<JPH::Mat44> matrices;
    mutable std::vector<math::Transform> model;

    RagdollImpl() = default;
    RagdollImpl(const RagdollImpl&) = delete;
    RagdollImpl& operator=(const RagdollImpl&) = delete;
    ~RagdollImpl() {
        for (RagdollPartState& part : parts) {
            if (auto* anchor = std::get_if<RootAnchor>(&part.motor);
                anchor != nullptr && anchor->constraint != nullptr) {
                world->system.RemoveConstraint(anchor->constraint);
            }
        }
        if (ragdoll != nullptr) {
            ragdoll->RemoveFromPhysicsSystem();
        }
    }
};

// A placement with the desc's scale: model units -> world meters.
[[nodiscard]] inline math::Transform world_from_model(const math::Transform& placement,
                                                      float meters_per_unit) noexcept {
    return {placement.translation, placement.rotation, math::Vec3{meters_per_unit, meters_per_unit, meters_per_unit}};
}

} // namespace bytee::anim::detail
