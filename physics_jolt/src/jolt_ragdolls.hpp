#pragma once

// Private: the ragdolls of one Jolt PhysicsSystem (a JoltWorld's own, or a game's through JoltBackend) — building them
// from RagdollBuilds and driving, reading and placing them. Handles index a slot list; freed slots are reused.

#include "jolt.hpp"

#include <bytee/anim/physics_backend.hpp>

#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace bytee::anim::detail {

// A root body's drive: a six-axis constraint to the fixed world whose motors pull the root toward its target. The
// constraint frame is the root's world transform at creation, so targets are offsets from it.
struct RootAnchor {
    JPH::Ref<JPH::SixDOFConstraint> constraint;
    math::Vec3 origin;
    math::Quat rotation;
};

// What drives a body toward its target: the anchor for the root, otherwise the constraint its joint limits made (owned
// by the Jolt ragdoll).
using BodyMotor = std::variant<RootAnchor, JPH::SwingTwistConstraint*, JPH::HingeConstraint*>;

// One ragdoll in Jolt.
struct JoltRagdoll {
    JPH::Ref<JPH::RagdollSettings> settings;
    JPH::Ref<JPH::Ragdoll> ragdoll;
    std::vector<BodyMotor> motors; // per body
    RagdollMotors springs;
    std::vector<JPH::Mat44> matrices; // scratch for reading and placing (sized once)
};

class JoltRagdolls {
private:
    JPH::PhysicsSystem* system_;
    JPH::ObjectLayer layer_;                      // the layer of every ragdoll body
    JPH::CollisionGroup::GroupID next_group_ = 0; // each ragdoll filters its own parent / child pairs
    std::vector<std::optional<JoltRagdoll>> slots_;

public:
    JoltRagdolls(JPH::PhysicsSystem& system, JPH::ObjectLayer layer) noexcept;
    JoltRagdolls(const JoltRagdolls&) = delete;
    JoltRagdolls& operator=(const JoltRagdolls&) = delete;
    ~JoltRagdolls(); // removes the ragdolls still there

    [[nodiscard]] Result<RagdollHandle> create(const RagdollBuild& build);
    void destroy(RagdollHandle handle) noexcept;
    void drive(RagdollHandle handle, std::span<const BodyDrive> bodies) noexcept;
    void read(RagdollHandle handle, std::span<math::Transform> bodies) noexcept;
    void teleport(RagdollHandle handle, std::span<const math::Transform> bodies) noexcept;
    void add_impulse(RagdollHandle handle, std::size_t body, math::Vec3 impulse) noexcept;
    [[nodiscard]] float max_speed(RagdollHandle handle) const noexcept;
    [[nodiscard]] bool is_asleep(RagdollHandle handle) const noexcept;

private:
    [[nodiscard]] JoltRagdoll& at(RagdollHandle handle) noexcept;
    [[nodiscard]] const JoltRagdoll& at(RagdollHandle handle) const noexcept;
    void remove(JoltRagdoll& ragdoll) noexcept;
};

// Builds a ragdoll's Jolt objects (in jolt_ragdoll_build.cpp); null ragdoll when the system has no room.
[[nodiscard]] Result<JoltRagdoll> build_jolt_ragdoll(JPH::PhysicsSystem& system, JPH::ObjectLayer layer,
                                                     JPH::CollisionGroup::GroupID group, const RagdollBuild& build);

} // namespace bytee::anim::detail
