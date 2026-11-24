#include "physics_impl.hpp"

#include <algorithm>
#include <utility>

namespace bytee::anim {

namespace {

// A motor's spring for `stiffness`: frequency stiffness * the desc's (mass-independent), or off at stiffness 0.
JPH::EMotorState configure_motor(JPH::MotorSettings& motor, float stiffness, const detail::RagdollImpl& impl) {
    if (stiffness <= 0.0f) {
        return JPH::EMotorState::Off;
    }
    motor.mSpringSettings = JPH::SpringSettings{JPH::ESpringMode::FrequencyAndDamping,
                                                stiffness * impl.motors.frequency, impl.motors.damping};
    return JPH::EMotorState::Position;
}

// Drives a part's joint toward `relative`: the part's rotation relative to its parent part.
void drive_joint(const detail::RagdollImpl& impl, JPH::HingeConstraint& hinge, float stiffness, math::Quat relative) {
    hinge.SetMotorState(configure_motor(hinge.GetMotorSettings(), stiffness, impl));
    hinge.SetTargetOrientationBS(detail::to_jolt(relative));
}

void drive_joint(const detail::RagdollImpl& impl, JPH::SwingTwistConstraint& joint, float stiffness,
                 math::Quat relative) {
    const JPH::EMotorState state = configure_motor(joint.GetSwingMotorSettings(), stiffness, impl);
    configure_motor(joint.GetTwistMotorSettings(), stiffness, impl);
    joint.SetSwingMotorState(state);
    joint.SetTwistMotorState(state);
    joint.SetTargetOrientationBS(detail::to_jolt(relative));
}

// Drives a root part toward `target` (its joint's world transform) with its anchor's six motors.
void drive_root(const detail::RagdollImpl& impl, detail::RootAnchor& anchor, float stiffness,
                const math::Transform& target) {
    using Axis = JPH::SixDOFConstraintSettings::EAxis;
    JPH::SixDOFConstraint& constraint = *anchor.constraint;
    for (int axis = 0; axis < Axis::Num; ++axis) {
        const auto each = static_cast<Axis>(axis);
        constraint.SetMotorState(each, configure_motor(constraint.GetMotorSettings(each), stiffness, impl));
    }
    constraint.SetTargetPositionCS(detail::to_jolt(target.translation - anchor.origin));
    constraint.SetTargetOrientationCS(
        detail::to_jolt(math::normalize(target.rotation * math::conjugate(anchor.rotation))));
}

} // namespace

Ragdoll::Ragdoll(std::unique_ptr<detail::RagdollImpl> impl) noexcept
    : impl_(std::move(impl)) {}
Ragdoll::Ragdoll(Ragdoll&&) noexcept = default;
Ragdoll& Ragdoll::operator=(Ragdoll&&) noexcept = default;
Ragdoll::~Ragdoll() = default;

std::size_t Ragdoll::part_count() const noexcept {
    return impl_->parts.size();
}

JointIndex Ragdoll::part_joint(std::size_t part) const noexcept {
    BYTEE_ANIM_ASSERT(part < impl_->parts.size(), "part {} out of range [0, {})", part, impl_->parts.size());
    return impl_->parts[part].joint;
}

float Ragdoll::mass() const noexcept {
    return impl_->mass;
}

float Ragdoll::meters_per_unit() const noexcept {
    return impl_->meters_per_unit;
}

std::optional<std::size_t> Ragdoll::part_of(JointIndex joint) const noexcept {
    BYTEE_ANIM_ASSERT(joint < impl_->part_of_joint.size(), "joint {} out of range [0, {})", joint,
                      impl_->part_of_joint.size());
    return impl_->part_of_joint[joint];
}

void Ragdoll::set_pose(const Pose& pose, const math::Transform& placement) noexcept {
    detail::RagdollImpl& impl = *impl_;
    to_model(*impl.skeleton, pose, impl.model);
    const math::Transform to_world = detail::world_from_model(placement, impl.meters_per_unit);
    for (std::size_t i = 0; i < impl.parts.size(); ++i) {
        const math::Transform world = to_world * impl.model[impl.parts[i].joint];
        impl.matrices[i] =
            JPH::Mat44::sRotationTranslation(detail::to_jolt(world.rotation), detail::to_jolt(world.translation));
    }
    impl.ragdoll->SetPose(JPH::RVec3::sZero(), impl.matrices.data());
    impl.ragdoll->SetLinearAndAngularVelocity(JPH::Vec3::sZero(), JPH::Vec3::sZero());
}

void Ragdoll::read_pose(Pose& pose, const math::Transform& placement) const noexcept {
    const detail::RagdollImpl& impl = *impl_;
    const Skeleton& skeleton = *impl.skeleton;
    JPH::RVec3 root;
    impl.ragdoll->GetPose(root, impl.matrices.data());

    // Model transforms of the given pose (scales and the joints without parts), then the parts' joints replaced by
    // their bodies, then every part joint back to a local transform.
    to_model(skeleton, pose, impl.model);
    const math::Transform to_model_space = math::inverse(detail::world_from_model(placement, impl.meters_per_unit));
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const std::optional<std::size_t> part = impl.part_of_joint[joint];
        const JointIndex parent = skeleton.parent(joint);
        if (part && impl.parts[*part].joint == joint) {
            const JPH::Mat44& matrix = impl.matrices[*part];
            const math::Transform world{detail::to_math(JPH::Vec3(root) + matrix.GetTranslation()),
                                        math::normalize(detail::to_math(matrix.GetQuaternion())),
                                        impl.model[joint].scale * impl.meters_per_unit};
            impl.model[joint] = to_model_space * world;
            const math::Transform parent_model = parent == k_no_parent ? math::Transform{} : impl.model[parent];
            const math::Transform local = math::inverse(parent_model) * impl.model[joint];
            pose.translations()[joint] = local.translation;
            pose.rotations()[joint] = math::normalize(local.rotation);
        } else if (parent != k_no_parent) {
            impl.model[joint] = impl.model[parent] * pose.local(joint);
        }
    }
}

void Ragdoll::drive(const Pose& target, const math::Transform& placement) noexcept {
    detail::RagdollImpl& impl = *impl_;
    BYTEE_ANIM_ASSERT(target.joint_count() == impl.skeleton->joint_count(), "the target has {} joints, the skeleton {}",
                      target.joint_count(), impl.skeleton->joint_count());
    to_model(*impl.skeleton, target, impl.model);
    const math::Transform to_world = detail::world_from_model(placement, impl.meters_per_unit);
    bool any_motor = false;
    for (detail::RagdollPartState& part : impl.parts) {
        const float stiffness = std::clamp(target.stiffness()[part.joint], 0.0f, 1.0f);
        any_motor = any_motor || stiffness > 0.0f;
        if (auto* anchor = std::get_if<detail::RootAnchor>(&part.motor)) {
            drive_root(impl, *anchor, stiffness, to_world * impl.model[part.joint]);
            continue;
        }
        // Bodies are their joints' frames, so the target of a part relative to its parent part is the same relative
        // rotation in model space (the placement cancels out).
        const math::Quat relative = math::normalize(
            math::conjugate(impl.model[impl.parts[*part.parent].joint].rotation) * impl.model[part.joint].rotation);
        if (auto* const* hinge = std::get_if<JPH::HingeConstraint*>(&part.motor)) {
            drive_joint(impl, **hinge, stiffness, relative);
        } else {
            drive_joint(impl, *std::get<JPH::SwingTwistConstraint*>(part.motor), stiffness, relative);
        }
    }
    if (any_motor) {
        impl.ragdoll->Activate(); // a sleeping ragdoll would ignore its motors
    }
}

void Ragdoll::add_impulse(JointIndex joint, math::Vec3 impulse) noexcept {
    const std::optional<std::size_t> part = part_of(joint);
    if (!part) {
        return;
    }
    impl_->world->system.GetBodyInterface().AddImpulse(impl_->ragdoll->GetBodyID(static_cast<int>(*part)),
                                                       detail::to_jolt(impulse));
}

void Ragdoll::set_velocity(math::Vec3 velocity) noexcept {
    impl_->ragdoll->SetLinearVelocity(detail::to_jolt(velocity));
}

float Ragdoll::max_speed() const noexcept {
    const JPH::BodyInterface& bodies = impl_->world->system.GetBodyInterface();
    float fastest = 0.0f;
    for (const JPH::BodyID body : impl_->ragdoll->GetBodyIDs()) {
        fastest = std::max(fastest, bodies.GetLinearVelocity(body).Length());
    }
    return fastest;
}

bool Ragdoll::is_active() const noexcept {
    return impl_->ragdoll->IsActive();
}

} // namespace bytee::anim
