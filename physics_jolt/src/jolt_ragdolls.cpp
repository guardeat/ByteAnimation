#include "jolt_ragdolls.hpp"

#include <algorithm>
#include <utility>

namespace bytee::anim::detail {

namespace {

// A motor's spring for `stiffness`: frequency stiffness * the ragdoll's (mass-independent), or off at stiffness 0.
JPH::EMotorState configure_motor(JPH::MotorSettings& motor, float stiffness, const RagdollMotors& springs) {
    if (stiffness <= 0.0f) {
        return JPH::EMotorState::Off;
    }
    motor.mSpringSettings =
        JPH::SpringSettings{JPH::ESpringMode::FrequencyAndDamping, stiffness * springs.frequency, springs.damping};
    return JPH::EMotorState::Position;
}

// Drives the root toward its world transform with its anchor's six motors.
void drive_body(RootAnchor& anchor, const BodyDrive& drive, const RagdollMotors& springs) {
    using Axis = JPH::SixDOFConstraintSettings::EAxis;
    JPH::SixDOFConstraint& constraint = *anchor.constraint;
    for (int axis = 0; axis < Axis::Num; ++axis) {
        const auto each = static_cast<Axis>(axis);
        constraint.SetMotorState(each, configure_motor(constraint.GetMotorSettings(each), drive.stiffness, springs));
    }
    constraint.SetTargetPositionCS(to_jolt(drive.target.translation - anchor.origin));
    constraint.SetTargetOrientationCS(
        to_jolt(math::normalize(drive.target.rotation * math::conjugate(anchor.rotation))));
}

// Drives a body's joint toward its rotation relative to its parent body.
void drive_body(JPH::HingeConstraint* hinge, const BodyDrive& drive, const RagdollMotors& springs) {
    hinge->SetMotorState(configure_motor(hinge->GetMotorSettings(), drive.stiffness, springs));
    hinge->SetTargetOrientationBS(to_jolt(drive.target.rotation));
}

void drive_body(JPH::SwingTwistConstraint* joint, const BodyDrive& drive, const RagdollMotors& springs) {
    const JPH::EMotorState state = configure_motor(joint->GetSwingMotorSettings(), drive.stiffness, springs);
    configure_motor(joint->GetTwistMotorSettings(), drive.stiffness, springs);
    joint->SetSwingMotorState(state);
    joint->SetTwistMotorState(state);
    joint->SetTargetOrientationBS(to_jolt(drive.target.rotation));
}

} // namespace

JoltRagdolls::JoltRagdolls(JPH::PhysicsSystem& system, JPH::ObjectLayer layer) noexcept
    : system_(&system)
    , layer_(layer) {}

JoltRagdolls::~JoltRagdolls() {
    for (std::optional<JoltRagdoll>& slot : slots_) {
        if (slot) {
            remove(*slot);
        }
    }
}

Result<RagdollHandle> JoltRagdolls::create(const RagdollBuild& build) {
    Result<JoltRagdoll> ragdoll = build_jolt_ragdoll(*system_, layer_, next_group_++, build);
    if (!ragdoll) {
        return std::unexpected{std::move(ragdoll).error()};
    }
    const auto free = std::ranges::find_if(slots_, [](const std::optional<JoltRagdoll>& slot) { return !slot; });
    const auto index = static_cast<std::size_t>(free - slots_.begin());
    if (free == slots_.end()) {
        slots_.emplace_back(*std::move(ragdoll));
    } else {
        free->emplace(*std::move(ragdoll));
    }
    return RagdollHandle{static_cast<std::uint32_t>(index)};
}

void JoltRagdolls::destroy(RagdollHandle handle) noexcept {
    remove(at(handle));
    slots_[handle.index()].reset();
}

void JoltRagdolls::remove(JoltRagdoll& ragdoll) noexcept {
    if (auto* anchor = std::get_if<RootAnchor>(&ragdoll.motors.front()); anchor != nullptr) {
        system_->RemoveConstraint(anchor->constraint);
    }
    ragdoll.ragdoll->RemoveFromPhysicsSystem();
}

JoltRagdoll& JoltRagdolls::at(RagdollHandle handle) noexcept {
    BYTEE_ANIM_ASSERT(handle.is_valid() && handle.index() < slots_.size() && slots_[handle.index()].has_value(),
                      "unknown ragdoll {}", handle.is_valid() ? handle.index() : 0u);
    return *slots_[handle.index()];
}

const JoltRagdoll& JoltRagdolls::at(RagdollHandle handle) const noexcept {
    BYTEE_ANIM_ASSERT(handle.is_valid() && handle.index() < slots_.size() && slots_[handle.index()].has_value(),
                      "unknown ragdoll {}", handle.is_valid() ? handle.index() : 0u);
    return *slots_[handle.index()];
}

void JoltRagdolls::drive(RagdollHandle handle, std::span<const BodyDrive> bodies) noexcept {
    JoltRagdoll& ragdoll = at(handle);
    BYTEE_ANIM_ASSERT(bodies.size() == ragdoll.motors.size(), "{} drives for {} bodies", bodies.size(),
                      ragdoll.motors.size());
    bool any_motor = false;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        any_motor = any_motor || bodies[i].stiffness > 0.0f;
        std::visit([&](auto& motor) { drive_body(motor, bodies[i], ragdoll.springs); }, ragdoll.motors[i]);
    }
    if (any_motor) {
        ragdoll.ragdoll->Activate(); // a sleeping ragdoll would ignore its motors
    }
}

void JoltRagdolls::read(RagdollHandle handle, std::span<math::Transform> bodies) noexcept {
    JoltRagdoll& ragdoll = at(handle);
    BYTEE_ANIM_ASSERT(bodies.size() == ragdoll.matrices.size(), "{} transforms for {} bodies", bodies.size(),
                      ragdoll.matrices.size());
    JPH::RVec3 root;
    ragdoll.ragdoll->GetPose(root, ragdoll.matrices.data());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const JPH::Mat44& matrix = ragdoll.matrices[i];
        bodies[i] = {to_math(JPH::Vec3(root) + matrix.GetTranslation()),
                     math::normalize(to_math(matrix.GetQuaternion())), math::Vec3{1.0f, 1.0f, 1.0f}};
    }
}

void JoltRagdolls::teleport(RagdollHandle handle, std::span<const math::Transform> bodies) noexcept {
    JoltRagdoll& ragdoll = at(handle);
    BYTEE_ANIM_ASSERT(bodies.size() == ragdoll.matrices.size(), "{} transforms for {} bodies", bodies.size(),
                      ragdoll.matrices.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        ragdoll.matrices[i] =
            JPH::Mat44::sRotationTranslation(to_jolt(bodies[i].rotation), to_jolt(bodies[i].translation));
    }
    ragdoll.ragdoll->SetPose(JPH::RVec3::sZero(), ragdoll.matrices.data());
    ragdoll.ragdoll->SetLinearAndAngularVelocity(JPH::Vec3::sZero(), JPH::Vec3::sZero());
}

void JoltRagdolls::add_impulse(RagdollHandle handle, std::size_t body, math::Vec3 impulse) noexcept {
    const JoltRagdoll& ragdoll = at(handle);
    BYTEE_ANIM_ASSERT(body < ragdoll.motors.size(), "body {} out of range [0, {})", body, ragdoll.motors.size());
    system_->GetBodyInterface().AddImpulse(ragdoll.ragdoll->GetBodyID(static_cast<int>(body)), to_jolt(impulse));
}

float JoltRagdolls::max_speed(RagdollHandle handle) const noexcept {
    const JPH::BodyInterface& bodies = system_->GetBodyInterface();
    float fastest = 0.0f;
    for (const JPH::BodyID body : at(handle).ragdoll->GetBodyIDs()) {
        fastest = std::max(fastest, bodies.GetLinearVelocity(body).Length());
    }
    return fastest;
}

bool JoltRagdolls::is_asleep(RagdollHandle handle) const noexcept {
    return !at(handle).ragdoll->IsActive();
}

} // namespace bytee::anim::detail
