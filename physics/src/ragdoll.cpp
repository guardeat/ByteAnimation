#include <bytee/anim/detail/ragdoll.hpp>

#include <algorithm>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <variant>

namespace bytee::anim::detail {

namespace {

// A world transform without scale: what a body's frame is.
[[nodiscard]] math::Transform unscaled(const math::Transform& transform) noexcept {
    return {transform.translation, math::normalize(transform.rotation), math::Vec3{1.0f, 1.0f, 1.0f}};
}

// A part of the articulation: its frame at its joint (world meters, unscaled), its capsule following the bone (from →
// to in the joint's frame, model units scaled to meters). Capsules run along their local +Y and their caps add the
// radius at both ends, so the cylinder is the bone minus two radii: the capsule spans the bone exactly (a sphere when
// the bone is shorter than its diameter).
[[nodiscard]] physics::PartDesc articulation_part(const RagdollPart& part, float meters_per_unit,
                                                  const math::Transform& frame) {
    const math::Vec3 from = part.from * meters_per_unit;
    const math::Vec3 to = part.to * meters_per_unit;
    const float radius = part.radius * meters_per_unit;
    const math::Vec3 bone = math::normalize_or(to - from, math::axis::y);
    const physics::PartJoint joint = std::visit(
        [bone](const auto& limits) -> physics::PartJoint {
            if constexpr (std::is_same_v<std::decay_t<decltype(limits)>, HingeLimits>) {
                return physics::HingeLimits{.axis = math::normalize(limits.axis),
                                            .limits = {.min = limits.min, .max = limits.max}};
            } else {
                return physics::SwingTwistLimits{.twist_axis = bone,
                                                 .swing = limits.swing,
                                                 .twist = {.min = limits.twist_min, .max = limits.twist_max}};
            }
        },
        part.limits);
    return {.transform = frame,
            .shape = physics::Capsule{.radius = radius,
                                      .half_height = std::max(0.5f * math::distance(from, to) - radius, 1e-3f)},
            .shape_offset = {.translation = (from + to) * 0.5f, .rotation = math::from_to(math::axis::y, bone)},
            .mass = part.mass,
            .parent = part.parent ? std::optional{static_cast<std::uint32_t>(*part.parent)} : std::nullopt,
            .joint = joint};
}

} // namespace

Ragdoll::Ragdoll(physics::World& world, const Skeleton& skeleton, const RagdollDesc& desc)
    : world_(&world)
    , skeleton_(&skeleton)
    , meters_per_unit_(desc.meters_per_unit)
    , forward_(desc.forward)
    , part_of_joint_(skeleton.joint_count())
    , model_(skeleton.joint_count())
    , bodies_(desc.parts.size())
    , drives_(desc.parts.size()) {
    parts_.reserve(desc.parts.size());
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        parts_.push_back({.joint = desc.parts[i].joint, .parent = desc.parts[i].parent});
        part_of_joint_[desc.parts[i].joint] = i;
        mass_ += desc.parts[i].mass;
    }
    // Joints without a part follow their nearest ancestor's part (none above the pelvis).
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        if (!part_of_joint_[joint] && !skeleton.is_root(joint)) {
            part_of_joint_[joint] = part_of_joint_[skeleton.parent(joint)];
        }
    }
}

Result<Ragdoll> Ragdoll::create(physics::World& world, const Skeleton& skeleton, const RagdollDesc& desc,
                                const math::Transform& placement, const Pose& pose, physics::Layer layer) {
    if (Result<void> valid = validate_ragdoll_desc(skeleton, desc); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (pose.joint_count() != skeleton.joint_count()) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll: the pose has {} joints, the skeleton {}",
                          pose.joint_count(), skeleton.joint_count());
    }
    Ragdoll ragdoll{world, skeleton, desc};
    to_model(skeleton, pose, ragdoll.model_);
    const math::Transform to_world = ragdoll.world_from_model(placement);
    std::vector<physics::PartDesc> parts;
    parts.reserve(desc.parts.size());
    for (const RagdollPart& part : desc.parts) {
        parts.push_back(articulation_part(part, desc.meters_per_unit, unscaled(to_world * ragdoll.model_[part.joint])));
    }
    // Parts keep the friction ByteAnimation's ragdolls always had (Jolt's default for ragdoll parts).
    physics::Result<physics::ArticulationId> articulation =
        world.create_articulation({.parts = parts,
                                   .layer = layer,
                                   .material = {.friction = 0.2f},
                                   .springs = {.frequency = desc.motors.frequency, .damping = desc.motors.damping}});
    if (!articulation) {
        const physics::Error& error = articulation.error();
        return make_error(error.code == physics::ErrorCode::CapacityExceeded ? ErrorCode::CapacityExceeded
                                                                             : ErrorCode::InvalidArgument,
                          "ragdoll: {}", error.message);
    }
    ragdoll.articulation_ = *articulation;
    return ragdoll;
}

Ragdoll::Ragdoll(Ragdoll&& other) noexcept
    : world_(other.world_)
    , articulation_(std::exchange(other.articulation_, physics::ArticulationId{}))
    , skeleton_(other.skeleton_)
    , meters_per_unit_(other.meters_per_unit_)
    , mass_(other.mass_)
    , forward_(other.forward_)
    , parts_(std::move(other.parts_))
    , part_of_joint_(std::move(other.part_of_joint_))
    , model_(std::move(other.model_))
    , bodies_(std::move(other.bodies_))
    , drives_(std::move(other.drives_)) {}

Ragdoll& Ragdoll::operator=(Ragdoll&& other) noexcept {
    if (this != &other) {
        if (articulation_.is_valid()) {
            world_->destroy_articulation(articulation_);
        }
        world_ = other.world_;
        articulation_ = std::exchange(other.articulation_, physics::ArticulationId{});
        skeleton_ = other.skeleton_;
        meters_per_unit_ = other.meters_per_unit_;
        mass_ = other.mass_;
        forward_ = other.forward_;
        parts_ = std::move(other.parts_);
        part_of_joint_ = std::move(other.part_of_joint_);
        model_ = std::move(other.model_);
        bodies_ = std::move(other.bodies_);
        drives_ = std::move(other.drives_);
    }
    return *this;
}

Ragdoll::~Ragdoll() {
    if (articulation_.is_valid()) {
        world_->destroy_articulation(articulation_);
    }
}

JointIndex Ragdoll::part_joint(std::size_t part) const noexcept {
    BYTEE_ANIM_ASSERT(part < parts_.size(), "part {} out of range [0, {})", part, parts_.size());
    return parts_[part].joint;
}

std::optional<std::size_t> Ragdoll::part_of(JointIndex joint) const noexcept {
    BYTEE_ANIM_ASSERT(joint < part_of_joint_.size(), "joint {} out of range [0, {})", joint, part_of_joint_.size());
    return part_of_joint_[joint];
}

math::Transform Ragdoll::world_from_model(const math::Transform& placement) const noexcept {
    return {placement.translation, placement.rotation,
            math::Vec3{meters_per_unit_, meters_per_unit_, meters_per_unit_}};
}

void Ragdoll::set_pose(const Pose& pose, const math::Transform& placement) noexcept {
    to_model(*skeleton_, pose, model_);
    const math::Transform to_world = world_from_model(placement);
    for (std::size_t i = 0; i < parts_.size(); ++i) {
        bodies_[i] = unscaled(to_world * model_[parts_[i].joint]);
    }
    world_->teleport(articulation_, bodies_);
}

void Ragdoll::read_pose(Pose& pose, const math::Transform& placement) const noexcept {
    const Skeleton& skeleton = *skeleton_;
    world_->read(articulation_, bodies_);
    // Model transforms of the given pose (scales and the joints without parts), then the parts' joints replaced by
    // their bodies, then every part joint back to a local transform.
    to_model(skeleton, pose, model_);
    const math::Transform to_model_space = math::inverse(world_from_model(placement));
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const std::optional<std::size_t> part = part_of_joint_[joint];
        if (part && parts_[*part].joint == joint) {
            const math::Transform& body = bodies_[*part];
            const math::Transform world{body.translation, body.rotation, model_[joint].scale * meters_per_unit_};
            model_[joint] = to_model_space * world;
            const math::Transform parent = skeleton.is_root(joint) ? math::Transform{} : model_[skeleton.parent(joint)];
            const math::Transform local = math::inverse(parent) * model_[joint];
            pose.translations()[joint] = local.translation;
            pose.rotations()[joint] = math::normalize(local.rotation);
        } else if (!skeleton.is_root(joint)) {
            model_[joint] = model_[skeleton.parent(joint)] * pose.local(joint);
        }
    }
}

void Ragdoll::drive(const Pose& target, const math::Transform& placement) noexcept {
    BYTEE_ANIM_ASSERT(target.joint_count() == skeleton_->joint_count(), "the target has {} joints, the skeleton {}",
                      target.joint_count(), skeleton_->joint_count());
    to_model(*skeleton_, target, model_);
    const math::Transform to_world = world_from_model(placement);
    for (std::size_t i = 0; i < parts_.size(); ++i) {
        const Part& part = parts_[i];
        const float stiffness = std::clamp(target.stiffness()[part.joint], 0.0f, 1.0f);
        if (!part.parent) {
            drives_[i] = {.target = unscaled(to_world * model_[part.joint]), .strength = stiffness};
            continue;
        }
        // Bodies are their joints' frames, so the target of a part relative to its parent part is the same relative
        // rotation in model space (the placement cancels out).
        const math::Quat relative =
            math::normalize(math::conjugate(model_[parts_[*part.parent].joint].rotation) * model_[part.joint].rotation);
        drives_[i] = {.target = {.rotation = relative}, .strength = stiffness};
    }
    world_->drive(articulation_, drives_);
}

void Ragdoll::add_impulse(JointIndex joint, math::Vec3 impulse) noexcept {
    if (const std::optional<std::size_t> part = part_of(joint)) {
        world_->add_impulse(world_->part_body(articulation_, static_cast<std::uint32_t>(*part)), impulse);
    }
}

} // namespace bytee::anim::detail
