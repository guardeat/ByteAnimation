#include "physics_impl.hpp"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <algorithm>
#include <numbers>
#include <utility>

namespace bytee::anim {

namespace {

constexpr float k_pi = std::numbers::pi_v<float>;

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

// Limits Jolt accepts: swing within [0, pi], twist and hinge ranges containing the rest pose (0) within [-pi, pi].
[[nodiscard]] bool limits_are_valid(const JointLimits& limits) {
    if (const auto* swing_twist = std::get_if<SwingTwistLimits>(&limits)) {
        return swing_twist->swing >= 0.0f && swing_twist->swing <= k_pi && swing_twist->twist_min >= -k_pi &&
               swing_twist->twist_min <= 0.0f && swing_twist->twist_max >= 0.0f && swing_twist->twist_max <= k_pi;
    }
    const HingeLimits& hinge = std::get<HingeLimits>(limits);
    return math::length(hinge.axis) > 1e-6f && hinge.min >= -k_pi && hinge.min <= 0.0f && hinge.max >= 0.0f &&
           hinge.max <= k_pi;
}

// A swing-twist joint at the part's joint: twisting about the bone, swinging away from it.
JPH::Ref<JPH::TwoBodyConstraintSettings> swing_twist_at(const SwingTwistLimits& limits, const RagdollPart& part,
                                                        const math::Transform& world) {
    const math::Vec3 bone = math::normalize_or(world.rotation * (part.to - part.from), math::axis::y);
    auto settings = new JPH::SwingTwistConstraintSettings();
    settings->mSpace = JPH::EConstraintSpace::WorldSpace;
    settings->mPosition1 = settings->mPosition2 = detail::to_jolt(world.translation);
    settings->mTwistAxis1 = settings->mTwistAxis2 = detail::to_jolt(bone);
    settings->mPlaneAxis1 = settings->mPlaneAxis2 = detail::to_jolt(math::perpendicular(bone));
    settings->mNormalHalfConeAngle = limits.swing;
    settings->mPlaneHalfConeAngle = limits.swing;
    settings->mTwistMinAngle = limits.twist_min;
    settings->mTwistMaxAngle = limits.twist_max;
    return settings;
}

// A hinge at the part's joint: rotating about the limits' axis only; its zero angle is the pose at creation.
JPH::Ref<JPH::TwoBodyConstraintSettings> hinge_at(const HingeLimits& limits, const RagdollPart& part,
                                                  const math::Transform& world) {
    const math::Vec3 axis = math::normalize(world.rotation * limits.axis);
    const math::Vec3 bone = world.rotation * (part.to - part.from);
    const math::Vec3 normal = math::normalize_or(bone - axis * math::dot(bone, axis), math::perpendicular(axis));
    auto settings = new JPH::HingeConstraintSettings();
    settings->mSpace = JPH::EConstraintSpace::WorldSpace;
    settings->mPoint1 = settings->mPoint2 = detail::to_jolt(world.translation);
    settings->mHingeAxis1 = settings->mHingeAxis2 = detail::to_jolt(axis);
    settings->mNormalAxis1 = settings->mNormalAxis2 = detail::to_jolt(normal);
    settings->mLimitsMin = limits.min;
    settings->mLimitsMax = limits.max;
    return settings;
}

JPH::Ref<JPH::TwoBodyConstraintSettings> joint_at(const RagdollPart& part, const math::Transform& world) {
    if (const auto* hinge = std::get_if<HingeLimits>(&part.limits)) {
        return hinge_at(*hinge, part, world);
    }
    return swing_twist_at(std::get<SwingTwistLimits>(part.limits), part, world);
}

// A root part's anchor: a six-axis constraint between the fixed world and the root body, every axis free (its motors
// start off), framed at the root joint's world transform.
detail::RootAnchor anchor_root(detail::RagdollImpl& impl, std::size_t part, const math::Transform& world) {
    JPH::SixDOFConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPosition1 = settings.mPosition2 = detail::to_jolt(world.translation);
    for (int axis = 0; axis < JPH::SixDOFConstraintSettings::EAxis::Num; ++axis) {
        settings.MakeFreeAxis(static_cast<JPH::SixDOFConstraintSettings::EAxis>(axis));
    }
    JPH::PhysicsSystem& system = impl.world->system;
    const JPH::BodyLockWrite lock{system.GetBodyLockInterface(), impl.ragdoll->GetBodyID(static_cast<int>(part))};
    JPH::Ref<JPH::SixDOFConstraint> constraint =
        static_cast<JPH::SixDOFConstraint*>(settings.Create(JPH::Body::sFixedToWorld, lock.GetBody()));
    system.AddConstraint(constraint);
    return {.constraint = std::move(constraint), .origin = world.translation, .rotation = world.rotation};
}

// The motor of every part: an anchor for a root part, otherwise the constraint Jolt created from its limits.
void find_motors(detail::RagdollImpl& impl, const RagdollDesc& desc, const math::Transform& to_world) {
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        if (!desc.parts[i].parent) {
            impl.parts[i].motor = anchor_root(impl, i, to_world * impl.model[desc.parts[i].joint]);
            continue;
        }
        const int index = impl.settings->GetConstraintIndexForBodyIndex(static_cast<int>(i));
        JPH::TwoBodyConstraint* constraint = impl.ragdoll->GetConstraint(index);
        if (std::holds_alternative<HingeLimits>(desc.parts[i].limits)) {
            impl.parts[i].motor = static_cast<JPH::HingeConstraint*>(constraint);
        } else {
            impl.parts[i].motor = static_cast<JPH::SwingTwistConstraint*>(constraint);
        }
    }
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
    if (!(desc.motor_frequency >= 0.0f) || !(desc.motor_damping >= 0.0f)) {
        return make_error(ErrorCode::InvalidArgument, "create_ragdoll: motor frequency and damping must be >= 0");
    }

    auto impl = std::make_unique<detail::RagdollImpl>();
    impl->world = impl_.get();
    impl->skeleton = &skeleton;
    impl->meters_per_unit = desc.meters_per_unit;
    impl->motor_frequency = desc.motor_frequency;
    impl->motor_damping = desc.motor_damping;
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
        if (part.joint >= skeleton.joint_count() || (part.parent && *part.parent >= i) ||
            !limits_are_valid(part.limits)) {
            return make_error(ErrorCode::InvalidArgument, "create_ragdoll: part {} is not valid for this skeleton", i);
        }
        jolt_skeleton->AddJoint(std::string{skeleton.name(part.joint)},
                                part.parent ? static_cast<int>(*part.parent) : -1);
        impl->part_of_joint[part.joint] = i;
        impl->parts.push_back({.joint = part.joint, .parent = part.parent});
        impl->mass += part.mass;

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
            body.mToParent = joint_at(part, world);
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
    find_motors(*impl, desc, to_world);
    return Ragdoll{std::move(impl)};
}

} // namespace bytee::anim
