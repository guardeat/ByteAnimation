// The player's ragdoll mode: a powered ragdoll in its own small physics world.

#include "player.hpp"

#include <cmath>
#include <memory>
#include <utility>

namespace bytee::samples {

void Player::start_ragdoll() {
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    // A human (1.75 m) weighs about 70 kg; smaller and larger characters by volume.
    const float height = size_ * meters_per_unit_;
    const float mass = 70.0f * std::pow(height / 1.75f, 3.0f);
    anim::Result<anim::RagdollDesc> desc =
        anim::make_ragdoll_desc(skeleton, {.meters_per_unit = meters_per_unit_, .total_mass = mass});
    if (!desc) {
        return; // no pelvis: this model cannot become a ragdoll
    }
    auto world = std::make_unique<anim::PhysicsWorld>();
    world->add_ground(0.0f);
    anim::Result<anim::Ragdoll> ragdoll = world->create_ragdoll(skeleton, *desc, {}, pose_);
    if (!ragdoll) {
        return;
    }
    // A push toward the model's side, at the top of the body, so it falls over instead of folding in place.
    const anim::JointIndex top = look_goal_ ? look_joint_ : static_cast<anim::JointIndex>(skeleton.joint_count() - 1);
    ragdoll->add_impulse(top, math::cross(math::axis::y, facing_) * (0.25f * mass));
    world_ = std::move(world);
    ragdoll_.emplace(*std::move(ragdoll));
    ragdoll_root_ = desc->parts.front().joint;
}

void Player::stop_ragdoll() noexcept {
    ragdoll_.reset(); // before the world it lives in
    world_.reset();
}

// Powered ragdoll: the motors pull toward the animated pose, the simulation gives the pose (joints without a body keep
// the animation), optionally blended back toward the animation by stiffness.
void Player::update_ragdoll(float seconds) {
    if (!controls_.hold_root) {
        pose_.stiffness()[ragdoll_root_] = 0.0f;
    }
    animated_ = pose_;
    ragdoll_->drive(animated_, {});
    world_->step(seconds);
    ragdoll_->read_pose(pose_, {});
    if (controls_.blend_back) {
        anim::blend_poses(pose_, animated_, 1.0f, animated_.stiffness(), pose_);
    }
}

} // namespace bytee::samples
