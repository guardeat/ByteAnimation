#include "physics_impl.hpp"

#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <algorithm>
#include <utility>

namespace bytee::anim {

namespace {

// The capsule of `part` in its joint's frame, in meters.
JPH::Ref<JPH::ShapeSettings> capsule_of(const RagdollPart& part, float meters_per_unit) {
    const math::Vec3 from = part.from * meters_per_unit;
    const math::Vec3 to = part.to * meters_per_unit;
    const float radius = part.radius * meters_per_unit;
    const float length = math::distance(from, to);
    // Jolt capsules run along +Y; the caps add the radius at both ends.
    const float half_height = std::max(0.5f * length - 0.5f * radius, 1e-3f);
    const math::Quat along = math::from_to(math::axis::y, math::normalize_or(to - from, math::axis::y));
    return new JPH::RotatedTranslatedShapeSettings(detail::to_jolt((from + to) * 0.5f), detail::to_jolt(along),
                                                   new JPH::CapsuleShapeSettings(half_height, radius));
}

// A swing-twist limit at the part's joint: twisting about the bone, swinging away from it.
JPH::Ref<JPH::SwingTwistConstraintSettings> limits_of(const RagdollPart& part, const math::Transform& world) {
    const math::Vec3 bone = math::normalize_or(world.rotation * (part.to - part.from), math::axis::y);
    auto settings = new JPH::SwingTwistConstraintSettings();
    settings->mSpace = JPH::EConstraintSpace::WorldSpace;
    settings->mPosition1 = settings->mPosition2 = detail::to_jolt(world.translation);
    settings->mTwistAxis1 = settings->mTwistAxis2 = detail::to_jolt(bone);
    settings->mPlaneAxis1 = settings->mPlaneAxis2 = detail::to_jolt(math::perpendicular(bone));
    settings->mNormalHalfConeAngle = part.swing_limit;
    settings->mPlaneHalfConeAngle = part.swing_limit;
    settings->mTwistMinAngle = part.twist_min;
    settings->mTwistMaxAngle = part.twist_max;
    return settings;
}

} // namespace

Result<Ragdoll> PhysicsWorld::create_ragdoll(const Skeleton& skeleton, const RagdollDesc& desc,
                                             const math::Transform& placement, const Pose& pose) {
    if (desc.skeleton_fingerprint != skeleton.fingerprint()) {
        return make_error(ErrorCode::InvalidArgument, "create_ragdoll: the desc was made for another skeleton");
    }
    if (pose.joint_count() != skeleton.joint_count()) {
        return make_error(ErrorCode::InvalidArgument, "create_ragdoll: the pose has {} joints, the skeleton {}",
                          pose.joint_count(), skeleton.joint_count());
    }
    if (desc.parts.empty()) {
        return make_error(ErrorCode::InvalidArgument, "create_ragdoll: the desc has no parts");
    }

    auto impl = std::make_unique<detail::RagdollImpl>();
    impl->system = &impl_->system;
    impl->skeleton = &skeleton;
    impl->meters_per_unit = desc.meters_per_unit;
    impl->part_of_joint.assign(skeleton.joint_count(), std::nullopt);
    impl->matrices.resize(desc.parts.size());
    impl->model.resize(skeleton.joint_count());
    to_model(skeleton, pose, impl->model);
    const math::Transform to_world = detail::world_from_model(placement, desc.meters_per_unit);

    auto jolt_skeleton = new JPH::Skeleton();
    impl->settings = new JPH::RagdollSettings();
    impl->settings->mSkeleton = jolt_skeleton;
    impl->settings->mParts.resize(desc.parts.size());
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        const RagdollPart& part = desc.parts[i];
        if (part.joint >= skeleton.joint_count() || (part.parent && *part.parent >= i)) {
            return make_error(ErrorCode::InvalidArgument, "create_ragdoll: part {} is not valid for this skeleton", i);
        }
        jolt_skeleton->AddJoint(std::string{skeleton.name(part.joint)},
                                part.parent ? static_cast<int>(*part.parent) : -1);
        impl->part_of_joint[part.joint] = i;
        impl->part_joints.push_back(part.joint);

        const math::Transform world = to_world * impl->model[part.joint];
        JPH::RagdollSettings::Part& body = impl->settings->mParts[i];
        body.SetShapeSettings(capsule_of(part, desc.meters_per_unit));
        body.mPosition = detail::to_jolt(world.translation);
        body.mRotation = detail::to_jolt(world.rotation);
        body.mMotionType = JPH::EMotionType::Dynamic;
        body.mObjectLayer = detail::layers::k_moving;
        body.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        body.mMassPropertiesOverride.mMass = part.mass;
        if (part.parent) {
            body.mToParent = limits_of(part, world);
        }
    }
    // Joints without a part follow their nearest ancestor's part (none above the pelvis).
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const JointIndex parent = skeleton.parent(joint);
        if (!impl->part_of_joint[joint] && parent != k_no_parent) {
            impl->part_of_joint[joint] = impl->part_of_joint[parent];
        }
    }

    jolt_skeleton->CalculateParentJointIndices();
    impl->settings->Stabilize();
    impl->settings->DisableParentChildCollisions();
    impl->settings->CalculateBodyIndexToConstraintIndex();
    impl->settings->CalculateConstraintIndexToBodyIdxPair();
    impl->ragdoll = impl->settings->CreateRagdoll(impl_->next_group++, 0, &impl_->system);
    if (impl->ragdoll == nullptr) {
        return make_error(ErrorCode::InvalidArgument, "create_ragdoll: the world has no room for {} more bodies",
                          desc.parts.size());
    }
    impl->ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    return Ragdoll{std::move(impl)};
}

Ragdoll::Ragdoll(std::unique_ptr<detail::RagdollImpl> impl) noexcept
    : impl_(std::move(impl)) {}
Ragdoll::Ragdoll(Ragdoll&&) noexcept = default;
Ragdoll& Ragdoll::operator=(Ragdoll&&) noexcept = default;
Ragdoll::~Ragdoll() = default;

std::size_t Ragdoll::part_count() const noexcept {
    return impl_->part_joints.size();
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
    for (std::size_t i = 0; i < impl.part_joints.size(); ++i) {
        const math::Transform world = to_world * impl.model[impl.part_joints[i]];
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
        if (part && impl.part_joints[*part] == joint) {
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

void Ragdoll::add_impulse(JointIndex joint, math::Vec3 impulse) noexcept {
    const std::optional<std::size_t> part = part_of(joint);
    if (!part) {
        return;
    }
    impl_->system->GetBodyInterface().AddImpulse(impl_->ragdoll->GetBodyID(static_cast<int>(*part)),
                                                 detail::to_jolt(impulse));
}

void Ragdoll::set_velocity(math::Vec3 velocity) noexcept {
    impl_->ragdoll->SetLinearVelocity(detail::to_jolt(velocity));
}

bool Ragdoll::is_active() const noexcept {
    return impl_->ragdoll->IsActive();
}

} // namespace bytee::anim
