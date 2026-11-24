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
    anim::Result<anim::RagdollDesc> desc = anim::make_ragdoll_desc(
        skeleton, {.meters_per_unit = meters_per_unit_, .total_mass = mass, .forward = facing_});
    if (!desc) {
        return; // no pelvis: this model cannot react physically
    }
    auto world = std::make_unique<anim::PhysicsWorld>();
    if (!world->add_ground(0.0f)) {
        return;
    }
    anim::Result<anim::Ragdoll> ragdoll = world->create_ragdoll(skeleton, *desc, {}, pose_);
    if (!ragdoll) {
        return;
    }
    world_ = std::move(world);
    reactions_.emplace(*std::move(ragdoll), skeleton, math::Transform{}, anim::ReactionOptions{.forward = facing_});
}

void Player::stop_physics() noexcept {
    reactions_.reset(); // before the world its ragdoll lives in
    world_.reset();
    placed_ = {};
}

// From the character's side (as it stands now), at the top of the body.
void Player::hit(float speed) {
    if (!reactions_) {
        return;
    }
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    const anim::JointIndex top = look_goal_ ? look_joint_ : static_cast<anim::JointIndex>(skeleton.joint_count() - 1);
    const math::Vec3 side = reactions_->placement().rotation * math::cross(math::axis::y, facing_);
    reactions_->hit(top, side * (speed * reactions_->ragdoll().mass()));
}

void Player::knock_down() noexcept {
    hit(2.0f);
}

void Player::get_up() noexcept {
    if (reactions_) {
        reactions_->get_up();
    }
}

// The reactions drive the ragdoll toward the animation and give the pose to draw, at their placement (meters; the
// scene is in model units).
void Player::update_physics(float seconds) {
    reactions_->drive(pose_, seconds);
    world_->step(seconds);
    reactions_->read_pose(pose_);
    const math::Transform& placement = reactions_->placement();
    placed_ = math::to_mat4(
        {.translation = placement.translation * (1.0f / meters_per_unit_), .rotation = placement.rotation});
}

} // namespace bytee::samples
