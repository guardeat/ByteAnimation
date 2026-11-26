#include "jolt_ragdolls.hpp"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <algorithm>
#include <string>
#include <utility>

namespace bytee::anim::detail {

namespace {

// The capsule of `body` in its frame (meters). Jolt capsules run along +Y and their caps add the radius at both ends,
// so the cylinder is the bone minus two radii: the capsule spans the bone exactly (a sphere when the bone is shorter
// than its diameter).
JPH::Ref<JPH::ShapeSettings> capsule_of(const BodyDesc& body) {
    const float length = math::distance(body.from, body.to);
    const float half_height = std::max(0.5f * length - body.radius, 1e-3f);
    const math::Quat along = math::from_to(math::axis::y, math::normalize_or(body.to - body.from, math::axis::y));
    return new JPH::RotatedTranslatedShapeSettings(to_jolt((body.from + body.to) * 0.5f), to_jolt(along),
                                                   new JPH::CapsuleShapeSettings(half_height, body.radius));
}

// A swing-twist joint at the body's origin: twisting about the bone, swinging away from it.
JPH::Ref<JPH::TwoBodyConstraintSettings> swing_twist_at(const SwingTwistLimits& limits, const BodyDesc& body) {
    const math::Vec3 bone = math::normalize_or(body.world.rotation * (body.to - body.from), math::axis::y);
    auto settings = new JPH::SwingTwistConstraintSettings();
    settings->mSpace = JPH::EConstraintSpace::WorldSpace;
    settings->mPosition1 = settings->mPosition2 = to_jolt(body.world.translation);
    settings->mTwistAxis1 = settings->mTwistAxis2 = to_jolt(bone);
    settings->mPlaneAxis1 = settings->mPlaneAxis2 = to_jolt(math::perpendicular(bone));
    settings->mNormalHalfConeAngle = limits.swing;
    settings->mPlaneHalfConeAngle = limits.swing;
    settings->mTwistMinAngle = limits.twist_min;
    settings->mTwistMaxAngle = limits.twist_max;
    return settings;
}

// A hinge at the body's origin: rotating about the limits' axis only; its zero angle is the pose at creation.
JPH::Ref<JPH::TwoBodyConstraintSettings> hinge_at(const HingeLimits& limits, const BodyDesc& body) {
    const math::Vec3 axis = math::normalize(body.world.rotation * limits.axis);
    const math::Vec3 bone = body.world.rotation * (body.to - body.from);
    const math::Vec3 normal = math::normalize_or(bone - axis * math::dot(bone, axis), math::perpendicular(axis));
    auto settings = new JPH::HingeConstraintSettings();
    settings->mSpace = JPH::EConstraintSpace::WorldSpace;
    settings->mPoint1 = settings->mPoint2 = to_jolt(body.world.translation);
    settings->mHingeAxis1 = settings->mHingeAxis2 = to_jolt(axis);
    settings->mNormalAxis1 = settings->mNormalAxis2 = to_jolt(normal);
    settings->mLimitsMin = limits.min;
    settings->mLimitsMax = limits.max;
    return settings;
}

JPH::Ref<JPH::TwoBodyConstraintSettings> joint_at(const BodyDesc& body) {
    if (const auto* hinge = std::get_if<HingeLimits>(&body.limits)) {
        return hinge_at(*hinge, body);
    }
    return swing_twist_at(std::get<SwingTwistLimits>(body.limits), body);
}

// The root's anchor: a six-axis constraint between the fixed world and the root body, every axis free (its motors
// start off), framed at the root's world transform.
RootAnchor anchor_root(JPH::PhysicsSystem& system, const JPH::Ragdoll& ragdoll, const math::Transform& world) {
    JPH::SixDOFConstraintSettings settings;
    settings.mSpace = JPH::EConstraintSpace::WorldSpace;
    settings.mPosition1 = settings.mPosition2 = to_jolt(world.translation);
    for (int axis = 0; axis < JPH::SixDOFConstraintSettings::EAxis::Num; ++axis) {
        settings.MakeFreeAxis(static_cast<JPH::SixDOFConstraintSettings::EAxis>(axis));
    }
    const JPH::BodyLockWrite lock{system.GetBodyLockInterface(), ragdoll.GetBodyID(0)};
    JPH::Ref<JPH::SixDOFConstraint> constraint =
        static_cast<JPH::SixDOFConstraint*>(settings.Create(JPH::Body::sFixedToWorld, lock.GetBody()));
    system.AddConstraint(constraint);
    return {.constraint = std::move(constraint), .origin = world.translation, .rotation = world.rotation};
}

// Jolt's ragdoll settings: one part per body, the joints from the limits.
JPH::Ref<JPH::RagdollSettings> settings_for(const RagdollBuild& build, JPH::ObjectLayer layer) {
    auto skeleton = new JPH::Skeleton();
    JPH::Ref<JPH::RagdollSettings> settings = new JPH::RagdollSettings();
    settings->mSkeleton = skeleton;
    settings->mParts.resize(build.bodies.size());
    for (std::size_t i = 0; i < build.bodies.size(); ++i) {
        const BodyDesc& body = build.bodies[i];
        skeleton->AddJoint("body_" + std::to_string(i), body.parent ? static_cast<int>(*body.parent) : -1);
        JPH::RagdollSettings::Part& part = settings->mParts[i];
        part.SetShapeSettings(capsule_of(body));
        part.mPosition = to_jolt(body.world.translation);
        part.mRotation = to_jolt(math::normalize(body.world.rotation));
        part.mMotionType = JPH::EMotionType::Dynamic;
        part.mObjectLayer = layer;
        part.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        part.mMassPropertiesOverride.mMass = body.mass;
        if (body.parent) {
            part.mToParent = joint_at(body);
        }
    }
    skeleton->CalculateParentJointIndices();
    settings->Stabilize();
    settings->DisableParentChildCollisions();
    settings->CalculateBodyIndexToConstraintIndex();
    settings->CalculateConstraintIndexToBodyIdxPair();
    return settings;
}

} // namespace

Result<JoltRagdoll> build_jolt_ragdoll(JPH::PhysicsSystem& system, JPH::ObjectLayer layer, const RagdollBuild& build) {
    if (build.bodies.empty() || build.bodies.front().parent) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll build: body 0 must be the root");
    }
    for (std::size_t i = 1; i < build.bodies.size(); ++i) {
        if (!build.bodies[i].parent || *build.bodies[i].parent >= i) {
            return make_error(ErrorCode::InvalidArgument, "ragdoll build: body {} needs an earlier parent", i);
        }
    }
    JoltRagdoll result{.settings = settings_for(build, layer),
                       .ragdoll = nullptr,
                       .motors = {},
                       .springs = build.motors,
                       .matrices = std::vector<JPH::Mat44>(build.bodies.size())};
    result.ragdoll = result.settings->CreateRagdoll(0, 0, &system);
    if (result.ragdoll == nullptr) {
        return make_error(ErrorCode::CapacityExceeded, "ragdoll: the world has no room for {} more bodies",
                          build.bodies.size());
    }
    // Jolt filters a ragdoll's parent / child pairs by its collision group, whose id must be unique in the system.
    // The root body's id is: unique among the system's live bodies, so ragdolls of any number of backends sharing a
    // system (a game's) never collide in filtering, and no counter has to be shared between them.
    result.ragdoll->SetGroupID(result.ragdoll->GetBodyID(0).GetIndexAndSequenceNumber());
    result.ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    // The motor of every body: the anchor for the root, otherwise the constraint Jolt made from its limits.
    result.motors.reserve(build.bodies.size());
    result.motors.emplace_back(anchor_root(system, *result.ragdoll, build.bodies.front().world));
    for (std::size_t i = 1; i < build.bodies.size(); ++i) {
        JPH::TwoBodyConstraint* constraint =
            result.ragdoll->GetConstraint(result.settings->GetConstraintIndexForBodyIndex(static_cast<int>(i)));
        if (std::holds_alternative<HingeLimits>(build.bodies[i].limits)) {
            result.motors.emplace_back(static_cast<JPH::HingeConstraint*>(constraint));
        } else {
            result.motors.emplace_back(static_cast<JPH::SwingTwistConstraint*>(constraint));
        }
    }
    return result;
}

} // namespace bytee::anim::detail
