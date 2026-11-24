#pragma once

// PhysicsWorld: a rigid body simulation (Jolt Physics) for ragdolls and the things they touch.
//
//   anim::PhysicsWorld world;               // gravity -Y, 60 Hz fixed steps
//   world.add_ground(0.0f);
//   anim::Result<anim::Ragdoll> ragdoll = world.create_ragdoll(skeleton, desc, placement, pose);
//   // every frame:
//   world.step(dt);
//   ragdoll->read_pose(pose, placement);
//
// World units are meters. Jolt stays private: no Jolt type appears in these headers. The simulation runs on the
// calling thread (deterministic for the same inputs). A world must outlive its ragdolls.

#include <bytee/anim/error.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <memory>

namespace bytee::anim {

class Ragdoll;
struct RagdollDesc;

struct PhysicsWorldDesc {
    math::Vec3 gravity{0.0f, -9.81f, 0.0f}; // m/s²
    float time_step = 1.0f / 60.0f;         // seconds per simulation step (> 0; asserted)
    std::size_t max_bodies = 4096;
};

namespace detail {
struct PhysicsWorldImpl;
} // namespace detail

class PhysicsWorld {
private:
    std::unique_ptr<detail::PhysicsWorldImpl> impl_;

public:
    explicit PhysicsWorld(const PhysicsWorldDesc& desc = {});
    ~PhysicsWorld();
    // Ragdolls refer to their world: it can be neither copied nor moved.
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    // A static, effectively infinite floor whose top is at `height` (meters). ErrorCode::CapacityExceeded when the
    // world holds max_bodies already.
    [[nodiscard]] Result<void> add_ground(float height = 0.0f, float friction = 0.8f);
    // A static box (a step, a wall), `half_extents` in meters. ErrorCode::CapacityExceeded as add_ground.
    [[nodiscard]] Result<void> add_box(const math::Transform& placement, math::Vec3 half_extents,
                                       float friction = 0.8f);

    // Advances the simulation by `seconds` in fixed steps (leftover time carries over to the next call), at most 8
    // per call: after a long hitch the backlog is dropped, keeping at most one step owed. Returns the steps taken.
    std::size_t step(float seconds) noexcept;

    // A ragdoll built from `desc` (made for `skeleton`), its joints placed at `pose` with the character's model space
    // at `placement` (translation and rotation in meters; the desc's meters_per_unit scales model units). The
    // skeleton must outlive the ragdoll. ErrorCode::InvalidArgument for a desc or pose of another skeleton.
    [[nodiscard]] Result<Ragdoll> create_ragdoll(const Skeleton& skeleton, const RagdollDesc& desc,
                                                 const math::Transform& placement, const Pose& pose);

    [[nodiscard]] std::size_t body_count() const noexcept;
    [[nodiscard]] float time_step() const noexcept;
};

} // namespace bytee::anim
