#pragma once

// JoltWorld: a physics world of its own (Jolt Physics) for physical characters and the scenery they touch — the
// PhysicsBackend to use when the game has no physics engine of its own.
//
//   anim::JoltWorld world;                  // gravity -Y, 60 Hz fixed steps
//   world.add_ground(0.0f);
//   auto hero = anim::PhysicalCharacter::create(world, skeleton, pose, placement);
//   // every frame:
//   hero->update(animated_pose, dt);
//   world.step(dt);
//   hero->read_pose(pose);
//
// World units are meters. Jolt stays private: no Jolt type appears here. The simulation runs on the calling thread
// (deterministic for the same inputs). A world outlives its characters.

#include <bytee/anim/error.hpp>
#include <bytee/anim/physics_backend.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <memory>

namespace bytee::anim {

struct JoltWorldDesc {
    math::Vec3 gravity{0.0f, -9.81f, 0.0f}; // m/s²
    float time_step = 1.0f / 60.0f;         // seconds per simulation step (> 0; asserted)
    std::size_t max_bodies = 4096;
};

namespace detail {
struct JoltWorldImpl;
} // namespace detail

class JoltWorld final : public PhysicsBackend {
private:
    std::unique_ptr<detail::JoltWorldImpl> impl_;

public:
    explicit JoltWorld(const JoltWorldDesc& desc = {});
    ~JoltWorld() override;
    // Characters refer to their world: it can be neither copied nor moved.
    JoltWorld(const JoltWorld&) = delete;
    JoltWorld& operator=(const JoltWorld&) = delete;

    // A static, effectively infinite floor whose top is at `height` (meters). ErrorCode::CapacityExceeded when the
    // world holds max_bodies already.
    [[nodiscard]] Result<void> add_ground(float height = 0.0f, float friction = 0.8f);
    // A static box (a step, a wall), `half_extents` in meters. ErrorCode::CapacityExceeded as add_ground.
    [[nodiscard]] Result<void> add_box(const math::Transform& placement, math::Vec3 half_extents,
                                       float friction = 0.8f);

    // Advances the simulation by `seconds` in fixed steps (leftover time carries over to the next call), at most 8
    // per call: after a long hitch the backlog is dropped, keeping at most one step owed. Returns the steps taken.
    std::size_t step(float seconds) noexcept;

    [[nodiscard]] std::size_t body_count() const noexcept;
    [[nodiscard]] float time_step() const noexcept;

    // PhysicsBackend.
    [[nodiscard]] Result<RagdollHandle> create_ragdoll(const RagdollBuild& build) override;
    void destroy_ragdoll(RagdollHandle ragdoll) noexcept override;
    void drive(RagdollHandle ragdoll, std::span<const BodyDrive> bodies) noexcept override;
    void read(RagdollHandle ragdoll, std::span<math::Transform> bodies) const noexcept override;
    void teleport(RagdollHandle ragdoll, std::span<const math::Transform> bodies) noexcept override;
    void add_impulse(RagdollHandle ragdoll, std::size_t body, math::Vec3 impulse) noexcept override;
    [[nodiscard]] float max_speed(RagdollHandle ragdoll) const noexcept override;
    [[nodiscard]] bool is_asleep(RagdollHandle ragdoll) const noexcept override;
};

} // namespace bytee::anim
