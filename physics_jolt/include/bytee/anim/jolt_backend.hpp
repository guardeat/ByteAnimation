#pragma once

// JoltBackend: physical characters in a Jolt Physics system the game already has — the PhysicsBackend to use when the
// game runs Jolt itself.
//
//   // The game: Jolt initialized (allocator, Factory, RegisterTypes), its PhysicsSystem created and filled.
//   anim::JoltBackend backend{physics_system, {.object_layer = layers::k_moving}};
//   auto hero = anim::PhysicalCharacter::create(backend, skeleton, pose, placement);
//   // every frame:
//   hero->update(animated_pose, dt);
//   physics_system.Update(dt, 1, &temp_allocator, &job_system); // the game steps its system
//   hero->read_pose(pose);
//
// The game owns everything Jolt: initialization and shutdown (the backend never touches Jolt's allocator, factory or
// trace hooks), the system, its layers and stepping. Ragdoll bodies are dynamic bodies on the given object layer; the
// game's layer filters decide what they collide with. Every call (creating, driving, reading, placing ragdolls, and
// destroying characters or the backend) must happen outside the game's PhysicsSystem::Update, on one thread at a time.
// Jolt must be the same build as the game's (bytee_anim_fetch_jolt uses an existing `Jolt` target), in single
// precision (a JPH_DOUBLE_PRECISION build is refused at compile time). The backend outlives its characters.
//
// No Jolt header is included: Jolt's namespace is the fixed `JPH` (Jolt v5.6.0 has no option to rename it), so the
// system is forward-declared.

#include <bytee/anim/error.hpp>
#include <bytee/anim/physics_backend.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>

namespace JPH {
class PhysicsSystem;
} // namespace JPH

namespace bytee::anim {

struct JoltBackendDesc {
    // The Jolt ObjectLayer of every ragdoll body: the game's layer for moving bodies. Jolt's ObjectLayer is 16 or 32
    // bits (JPH_OBJECT_LAYER_BITS); a value it cannot hold, or Jolt's invalid layer, is a programmer error (asserted).
    std::uint32_t object_layer = 0;
};

namespace detail {
class JoltRagdolls;
} // namespace detail

class JoltBackend final : public PhysicsBackend {
private:
    std::unique_ptr<detail::JoltRagdolls> ragdolls_;

public:
    // `system` must be initialized and outlive the backend; Jolt (allocator, factory) must stay initialized until the
    // backend is destroyed.
    JoltBackend(JPH::PhysicsSystem& system, const JoltBackendDesc& desc);
    // Removes the ragdolls still there (bodies and root anchors) from the system: those created through the interface
    // and never destroyed (characters, which destroy theirs, are gone before their backend).
    ~JoltBackend() override;
    // Characters refer to their backend: it can be neither copied nor moved.
    JoltBackend(const JoltBackend&) = delete;
    JoltBackend& operator=(const JoltBackend&) = delete;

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
