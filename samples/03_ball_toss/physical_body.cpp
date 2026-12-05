#include "physical_body.hpp"

#include <bytee/math/transform.hpp>
#include <bytee/samples/skinning.hpp>

#include <cmath>
#include <utility>

namespace bytee::samples {

std::optional<PhysicalBody> PhysicalBody::create(const Species& species, physics::World& world, physics::Layer layer,
                                                 const anim::Pose& pose, math::Vec3 position, float heading,
                                                 const anim::ReactionOptions& reactions) {
    if (!species.ragdoll) {
        return std::nullopt;
    }
    anim::Result<anim::PhysicalCharacter> character = anim::PhysicalCharacter::create(
        world, species.skeleton(), *species.ragdoll, pose, species.placement(position, heading), reactions, layer);
    if (!character) {
        return std::nullopt;
    }
    return std::optional<PhysicalBody>{std::in_place, species, *std::move(character), pose};
}

PhysicalBody::PhysicalBody(const Species& species, anim::PhysicalCharacter character, const anim::Pose& pose)
    : species_(&species)
    , character_(std::move(character))
    , pose_(pose)
    , model_(species.skeleton().joint_count())
    , skin_(species.model.asset.skins[0].joints.size()) {
    finish();
}

void PhysicalBody::drive(const anim::Pose& animated, math::Vec3 position, float heading, float seconds) {
    character_.set_placement(species_->placement(position, heading)); // ignored unless the body is up
    character_.update(animated, seconds);
}

void PhysicalBody::finish() {
    character_.read_pose(pose_);
    math::Transform placement = character_.placement();
    placement.scale = math::Vec3{species_->scale, species_->scale, species_->scale};
    placed_ = math::to_mat4(placement);
    anim::to_model_matrices(species_->skeleton(), pose_, model_);
    skin_matrices(species_->model.asset.skins[0], model_, placed_, skin_);
}

std::optional<NearestJoint> PhysicalBody::nearest_joint(math::Vec3 point) const noexcept {
    std::optional<NearestJoint> nearest;
    for (anim::JointIndex joint = 0; joint < model_.size(); ++joint) {
        const float distance = math::distance(joint_position(joint), point);
        if (!nearest || distance < nearest->distance) {
            nearest = NearestJoint{.joint = joint, .distance = distance};
        }
    }
    return nearest;
}

math::Vec3 PhysicalBody::position() const noexcept {
    math::Vec3 position = character_.placement().translation;
    position.y = 0.0f;
    return position;
}

// The placement turns the model's own forward onto the heading (Species::placement): undo that offset.
float PhysicalBody::heading() const noexcept {
    const math::Vec3 forward = character_.placement().rotation * species_->facing;
    return std::atan2(forward.x, forward.z);
}

math::Vec3 PhysicalBody::joint_position(anim::JointIndex joint) const noexcept {
    return math::transform_point(placed_, model_[joint].columns[3].xyz());
}

} // namespace bytee::samples
