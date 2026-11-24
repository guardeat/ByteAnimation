#pragma once

// PhysicsBackend: what ByteAnimation needs from a physics engine to simulate characters, so any engine (or a game's
// own world) can do it. bytee::anim_physics_jolt implements it with Jolt Physics (JoltWorld, a world of its own;
// JoltBackend, a game's existing Jolt system); a game with another engine implements it itself.
//
// The backend works per ragdoll, in world space and meters: a ragdoll is a tree of capsule bodies joined by limited
// joints with motors, its root body anchored to the world by motors of the same kind. Each frame a character makes
// one drive() call before the world steps and one read() call after — whole ragdolls at a time (spans), so the
// interface costs two virtual calls per character per frame, never one per joint. The backend never steps: whoever
// owns the world does (between drive and read).

#include <bytee/anim/error.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/math/transform.hpp>

#include <cstddef>
#include <optional>
#include <span>

namespace bytee::anim {

namespace tags {
struct Ragdoll;
} // namespace tags

// A ragdoll created by a backend.
using RagdollHandle = Id<tags::Ragdoll>;

// One rigid body of a ragdoll to create, in world space and meters.
struct BodyDesc {
    math::Transform world; // the body's frame (its joint's; unit scale)
    math::Vec3 from;       // capsule axis start and end, in the body's frame
    math::Vec3 to;
    float radius = 0.0f;
    float mass = 1.0f;                 // kg
    std::optional<std::size_t> parent; // an earlier body; none for the root (body 0), which is anchored to the world
    JointLimits limits;                // how it may rotate relative to its parent (ignored for the root)
};

struct RagdollBuild {
    std::span<const BodyDesc> bodies; // parents first; bodies of one ragdoll never collide with each other
    RagdollMotors motors;
};

// Where a body's motor pulls it, and how hard.
struct BodyDrive {
    // The root: its world transform (translation and rotation). Other bodies: the rotation relative to their parent
    // body (the translation is ignored: joints keep bodies together).
    math::Transform target;
    float stiffness = 0.0f; // in [0, 1]: spring frequency stiffness * motors.frequency; 0 turns the motor off
};

class PhysicsBackend {
public:
    virtual ~PhysicsBackend() = default;

    // Creates the bodies, joints and motors (motors off) of a ragdoll. ErrorCode::CapacityExceeded when the world has
    // no room; ErrorCode::InvalidArgument for a build the engine cannot make.
    [[nodiscard]] virtual Result<RagdollHandle> create_ragdoll(const RagdollBuild& build) = 0;
    // Removes the ragdoll's bodies, joints and motors from the world.
    virtual void destroy_ragdoll(RagdollHandle ragdoll) noexcept = 0;

    // Sets every body's motor (one entry per body), waking the ragdoll when any motor is on.
    virtual void drive(RagdollHandle ragdoll, std::span<const BodyDrive> bodies) noexcept = 0;
    // Every body's world transform (one entry per body).
    virtual void read(RagdollHandle ragdoll, std::span<math::Transform> bodies) const noexcept = 0;
    // Places every body (one entry per body) and stops all motion.
    virtual void teleport(RagdollHandle ragdoll, std::span<const math::Transform> bodies) noexcept = 0;
    // An impulse (N·s, world space) at a body's center of mass.
    virtual void add_impulse(RagdollHandle ragdoll, std::size_t body, math::Vec3 impulse) noexcept = 0;

    // The linear speed of the ragdoll's fastest body (m/s).
    [[nodiscard]] virtual float max_speed(RagdollHandle ragdoll) const noexcept = 0;
    // Whether the engine stopped simulating the ragdoll because it came to rest.
    [[nodiscard]] virtual bool is_asleep(RagdollHandle ragdoll) const noexcept = 0;

protected:
    PhysicsBackend() = default;
    PhysicsBackend(const PhysicsBackend&) = default;
    PhysicsBackend& operator=(const PhysicsBackend&) = default;
};

} // namespace bytee::anim
