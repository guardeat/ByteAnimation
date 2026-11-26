#include "jolt_ragdolls.hpp"

#include <bytee/anim/jolt_backend.hpp>

namespace bytee::anim {

namespace {

// The desc's layer as Jolt's ObjectLayer (16 or 32 bits, by JPH_OBJECT_LAYER_BITS). Jolt's invalid layer is the
// type's largest value, so a layer below it both fits and is valid.
JPH::ObjectLayer object_layer_of(const JoltBackendDesc& desc) noexcept {
    BYTEE_ANIM_ASSERT(desc.object_layer < JPH::cObjectLayerInvalid,
                      "object layer {} does not fit Jolt's {}-bit ObjectLayer (or is its invalid layer)",
                      desc.object_layer, JPH_OBJECT_LAYER_BITS);
    return static_cast<JPH::ObjectLayer>(desc.object_layer);
}

} // namespace

JoltBackend::JoltBackend(JPH::PhysicsSystem& system, const JoltBackendDesc& desc)
    : ragdolls_(std::make_unique<detail::JoltRagdolls>(system, object_layer_of(desc))) {}

JoltBackend::~JoltBackend() = default;

Result<RagdollHandle> JoltBackend::create_ragdoll(const RagdollBuild& build) {
    return ragdolls_->create(build);
}

void JoltBackend::destroy_ragdoll(RagdollHandle ragdoll) noexcept {
    ragdolls_->destroy(ragdoll);
}

void JoltBackend::drive(RagdollHandle ragdoll, std::span<const BodyDrive> bodies) noexcept {
    ragdolls_->drive(ragdoll, bodies);
}

void JoltBackend::read(RagdollHandle ragdoll, std::span<math::Transform> bodies) const noexcept {
    ragdolls_->read(ragdoll, bodies);
}

void JoltBackend::teleport(RagdollHandle ragdoll, std::span<const math::Transform> bodies) noexcept {
    ragdolls_->teleport(ragdoll, bodies);
}

void JoltBackend::add_impulse(RagdollHandle ragdoll, std::size_t body, math::Vec3 impulse) noexcept {
    ragdolls_->add_impulse(ragdoll, body, impulse);
}

float JoltBackend::max_speed(RagdollHandle ragdoll) const noexcept {
    return ragdolls_->max_speed(ragdoll);
}

bool JoltBackend::is_asleep(RagdollHandle ragdoll) const noexcept {
    return ragdolls_->is_asleep(ragdoll);
}

} // namespace bytee::anim
