// The player's physics mode: the character reacts (hits, falls, gets up) in its own small physics world.

#include "player.hpp"

#include <bytee/math/transform.hpp>

#include <cmath>
#include <memory>
#include <utility>

namespace bytee::samples {

void Player::start_physics() {
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    // A human (1.75 m) weighs about 70 kg; smaller and larger characters by volume.
    const float height = size_ * meters_per_unit_;
    const float mass = 70.0f * std::pow(height / 1.75f, 3.0f);
    auto world = std::make_unique<anim::JoltWorld>();
    if (!world->add_ground(0.0f)) {
        return;
    }
    anim::Result<anim::PhysicalCharacter> character = anim::PhysicalCharacter::create(
        *world, skeleton, pose_, {},
        {.body = {.meters_per_unit = meters_per_unit_, .total_mass = mass, .forward = facing_}});
    if (!character) {
        return; // no pelvis: this model cannot react physically
    }
    world_ = std::move(world);
    character_.emplace(*std::move(character));
}

void Player::stop_physics() noexcept {
    character_.reset(); // before the world its body lives in
    world_.reset();
    placed_ = {};
}

// From the character's side (as it stands now), at the top of the body.
void Player::hit(float speed) {
    if (!character_) {
        return;
    }
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    const anim::JointIndex top = look_goal_ ? look_joint_ : static_cast<anim::JointIndex>(skeleton.joint_count() - 1);
    const math::Vec3 side = character_->placement().rotation * math::cross(math::axis::y, facing_);
    character_->hit(top, side * (speed * character_->mass()));
}

void Player::knock_down() noexcept {
    hit(2.0f);
}

void Player::get_up() noexcept {
    if (character_) {
        character_->get_up();
    }
}

// The reactions drive the ragdoll toward the animation and give the pose to draw, at their placement (meters; the
// scene is in model units).
void Player::update_physics(float seconds) {
    character_->update(pose_, seconds);
    world_->step(seconds);
    character_->read_pose(pose_);
    const math::Transform& placement = character_->placement();
    placed_ = math::to_mat4(
        {.translation = placement.translation * (1.0f / meters_per_unit_), .rotation = placement.rotation});
}

} // namespace bytee::samples
