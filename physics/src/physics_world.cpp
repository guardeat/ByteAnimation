#include "physics_impl.hpp"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <algorithm>
#include <cmath>

namespace bytee::anim {

namespace {

constexpr JPH::uint k_max_body_pairs = 65536;
constexpr JPH::uint k_max_contact_constraints = 16384;
// At most this many steps per step() call: a long hitch drops time instead of simulating an ever longer backlog.
constexpr std::size_t k_max_steps_per_call = 8;

} // namespace

PhysicsWorld::PhysicsWorld(const PhysicsWorldDesc& desc)
    : impl_(std::make_unique<detail::PhysicsWorldImpl>()) {
    BYTEE_ANIM_ASSERT(desc.time_step > 0.0f && std::isfinite(desc.time_step), "time step {} is not positive",
                      desc.time_step);
    impl_->time_step = desc.time_step;
    impl_->system.Init(static_cast<JPH::uint>(desc.max_bodies), 0, k_max_body_pairs, k_max_contact_constraints,
                       impl_->broad_phase_layers, impl_->object_vs_broad_phase, impl_->object_pairs);
    impl_->system.SetGravity(detail::to_jolt(desc.gravity));
}

PhysicsWorld::~PhysicsWorld() = default;

Result<void> PhysicsWorld::add_ground(float height, float friction) {
    constexpr float k_extent = 2000.0f; // effectively infinite for characters
    return add_box({.translation = {0.0f, height - 1.0f, 0.0f}}, {k_extent, 1.0f, k_extent}, friction);
}

Result<void> PhysicsWorld::add_box(const math::Transform& placement, math::Vec3 half_extents, float friction) {
    JPH::BodyCreationSettings settings{new JPH::BoxShapeSettings(detail::to_jolt(half_extents)),
                                       detail::to_jolt(placement.translation), detail::to_jolt(placement.rotation),
                                       JPH::EMotionType::Static, detail::layers::k_static};
    settings.mFriction = friction;
    const JPH::BodyID body =
        impl_->system.GetBodyInterface().CreateAndAddBody(settings, JPH::EActivation::DontActivate);
    if (body.IsInvalid()) {
        return make_error(ErrorCode::CapacityExceeded, "add_box: the world has no room for another body");
    }
    return {};
}

std::size_t PhysicsWorld::step(float seconds) noexcept {
    detail::PhysicsWorldImpl& impl = *impl_;
    impl.leftover += std::max(seconds, 0.0f);
    std::size_t steps = 0;
    while (impl.leftover >= impl.time_step && steps < k_max_steps_per_call) {
        impl.system.Update(impl.time_step, 1, &impl.temp_allocator, &impl.job_system);
        impl.leftover -= impl.time_step;
        ++steps;
    }
    impl.leftover = std::min(impl.leftover, impl.time_step); // the dropped backlog of a hitch
    return steps;
}

std::size_t PhysicsWorld::body_count() const noexcept {
    return impl_->system.GetNumBodies();
}

float PhysicsWorld::time_step() const noexcept {
    return impl_->time_step;
}

} // namespace bytee::anim
