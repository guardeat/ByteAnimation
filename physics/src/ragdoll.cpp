#include <bytee/anim/detail/ragdoll.hpp>

#include <algorithm>
#include <utility>

namespace bytee::anim::detail {

namespace {

// A world transform without scale: what a body's frame is.
[[nodiscard]] math::Transform unscaled(const math::Transform& transform) noexcept {
    return {transform.translation, math::normalize(transform.rotation), math::Vec3{1.0f, 1.0f, 1.0f}};
}

} // namespace

Ragdoll::Ragdoll(PhysicsBackend& backend, const Skeleton& skeleton, const RagdollDesc& desc)
    : backend_(&backend)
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

Result<Ragdoll> Ragdoll::create(PhysicsBackend& backend, const Skeleton& skeleton, const RagdollDesc& desc,
                                const math::Transform& placement, const Pose& pose) {
    if (Result<void> valid = validate_ragdoll_desc(skeleton, desc); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (pose.joint_count() != skeleton.joint_count()) {
        return make_error(ErrorCode::InvalidArgument, "ragdoll: the pose has {} joints, the skeleton {}",
                          pose.joint_count(), skeleton.joint_count());
    }
    Ragdoll ragdoll{backend, skeleton, desc};
    to_model(skeleton, pose, ragdoll.model_);
    const math::Transform to_world = ragdoll.world_from_model(placement);
    std::vector<BodyDesc> bodies;
    bodies.reserve(desc.parts.size());
    for (const RagdollPart& part : desc.parts) {
        bodies.push_back({.world = unscaled(to_world * ragdoll.model_[part.joint]),
                          .from = part.from * desc.meters_per_unit,
                          .to = part.to * desc.meters_per_unit,
                          .radius = part.radius * desc.meters_per_unit,
                          .mass = part.mass,
                          .parent = part.parent,
                          .limits = part.limits});
    }
    Result<RagdollHandle> handle = backend.create_ragdoll({.bodies = bodies, .motors = desc.motors});
    if (!handle) {
        return std::unexpected{std::move(handle).error()};
    }
    ragdoll.handle_ = *handle;
    return ragdoll;
}

Ragdoll::Ragdoll(Ragdoll&& other) noexcept
    : backend_(other.backend_)
    , handle_(std::exchange(other.handle_, RagdollHandle{}))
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
        if (handle_.is_valid()) {
            backend_->destroy_ragdoll(handle_);
        }
        backend_ = other.backend_;
        handle_ = std::exchange(other.handle_, RagdollHandle{});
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
    if (handle_.is_valid()) {
        backend_->destroy_ragdoll(handle_);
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
    backend_->teleport(handle_, bodies_);
}

void Ragdoll::read_pose(Pose& pose, const math::Transform& placement) const noexcept {
    const Skeleton& skeleton = *skeleton_;
    backend_->read(handle_, bodies_);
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
            drives_[i] = {.target = unscaled(to_world * model_[part.joint]), .stiffness = stiffness};
            continue;
        }
        // Bodies are their joints' frames, so the target of a part relative to its parent part is the same relative
        // rotation in model space (the placement cancels out).
        const math::Quat relative =
            math::normalize(math::conjugate(model_[parts_[*part.parent].joint].rotation) * model_[part.joint].rotation);
        drives_[i] = {.target = {.rotation = relative}, .stiffness = stiffness};
    }
    backend_->drive(handle_, drives_);
}

void Ragdoll::add_impulse(JointIndex joint, math::Vec3 impulse) noexcept {
    if (const std::optional<std::size_t> part = part_of(joint)) {
        backend_->add_impulse(handle_, *part, impulse);
    }
}

} // namespace bytee::anim::detail
