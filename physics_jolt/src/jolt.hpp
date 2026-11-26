#pragma once

// Private: Jolt Physics includes, JoltWorld's collision layers, and conversions between ByteMath and Jolt types.
// Nothing outside physics_jolt/src includes this header.

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

// Jolt.h must come before every other Jolt header (it defines the macros they use); clang-format's include sorting
// would move it, so this block keeps its order.
// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
// clang-format on

// World positions (RVec3) are passed to Jolt as single-precision Vec3 (to_jolt below, Vec3(root) when reading a pose),
// which is only the same type when Jolt is built without double precision. A game whose Jolt uses double precision
// would need positions converted (and verified) first; until then such a build is refused here.
#ifdef JPH_DOUBLE_PRECISION
    #error "bytee::anim_physics_jolt does not support Jolt built with JPH_DOUBLE_PRECISION"
#endif

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace bytee::anim::detail {

// Two layers: static scenery and moving bodies. Static bodies never collide with each other.
namespace layers {
inline constexpr JPH::ObjectLayer k_static = 0;
inline constexpr JPH::ObjectLayer k_moving = 1;
inline constexpr JPH::uint k_count = 2;
} // namespace layers

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return layers::k_count; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return JPH::BroadPhaseLayer{static_cast<JPH::BroadPhaseLayer::Type>(layer)};
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
        return layer.GetValue() == layers::k_static ? "static" : "moving";
    }
#endif
};

class ObjectVsBroadPhaseFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad_phase) const override {
        return layer == layers::k_moving || broad_phase.GetValue() == layers::k_moving;
    }
};

class ObjectPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return a == layers::k_moving || b == layers::k_moving;
    }
};

[[nodiscard]] inline JPH::Vec3 to_jolt(math::Vec3 v) noexcept {
    return {v.x, v.y, v.z};
}
[[nodiscard]] inline JPH::Quat to_jolt(math::Quat q) noexcept {
    return {q.x, q.y, q.z, q.w};
}
[[nodiscard]] inline math::Vec3 to_math(JPH::Vec3Arg v) noexcept {
    return {v.GetX(), v.GetY(), v.GetZ()};
}
[[nodiscard]] inline math::Quat to_math(JPH::QuatArg q) noexcept {
    return {q.GetX(), q.GetY(), q.GetZ(), q.GetW()};
}

// Jolt's process-wide registry (allocator hooks, the type factory) as a reference-counted lease: the first lease
// initializes Jolt, the last releases it. This is the physics module's only process-wide state (Jolt requires it);
// worlds hold a lease, so users never see it.
class JoltRuntime {
public:
    JoltRuntime();
    ~JoltRuntime();
    JoltRuntime(const JoltRuntime&) = delete;
    JoltRuntime& operator=(const JoltRuntime&) = delete;
};

} // namespace bytee::anim::detail
