#include "player.hpp"

#include "skeleton_lines.hpp"

#include <bytee/samples/model_info.hpp>
#include <bytee/samples/skinning.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace bytee::samples {

Player::Player(CharacterModel model)
    : model_(std::move(model))
    , playback_(model_.asset.skeleton, model_.asset.clips)
    , pose_(model_.asset.skeleton)
    , model_matrices_(model_.asset.skeleton.joint_count())
    , joint_matrices_(model_.asset.skins[0].joints.size()) {
    lines_.reserve(2 * model_matrices_.size() + 6);
    update(0.0f);
    frame_joints();
    meters_per_unit_ = size_ > 10.0f ? 0.01f : 1.0f; // rigs over 10 units tall are in centimeters

    const anim::Skeleton& skeleton = model_.asset.skeleton;
    const std::optional<anim::JointIndex> head = head_joint(skeleton);
    std::vector<math::Transform> rest(skeleton.joint_count());
    anim::to_model(skeleton, anim::Pose{skeleton}, rest);
    facing_ = estimate_facing(skeleton, rest, head, size_);
    if (head) {
        look_at_ = LookAt::create(skeleton, playback_.goals(), *head, facing_, size_);
    }
}

// The size and center of the joints' bounds in the first pose shown.
void Player::frame_joints() {
    math::Vec3 low{1e30f, 1e30f, 1e30f};
    math::Vec3 high = -low;
    for (const math::Mat4& joint : model_matrices_) {
        low = math::min(low, joint.columns[3].xyz());
        high = math::max(high, joint.columns[3].xyz());
    }
    size_ = std::max(math::length(high - low), 1e-3f);
    center_ = (low + high) * 0.5f;
}

void Player::update(float seconds) {
    const auto start = std::chrono::steady_clock::now();
    if (look_at_) {
        look_at_->update(playback_.goals(), controls_.look_at, clock_, model_matrices_);
    }
    playback_.update(seconds, {.blend_weight = controls_.blend_weight,
                               .halflife = controls_.smooth_switches ? controls_.halflife : 1e-3f,
                               .rate = controls_.playing ? controls_.speed : 0.0f});
    pose_ = playback_.pose();
    for (float& stiffness : pose_.stiffness()) {
        stiffness *= controls_.stiffness_scale;
    }
    if (physics_) {
        placed_ = physics_->update(pose_, seconds);
    }
    anim::to_model_matrices(model_.asset.skeleton, pose_, model_matrices_);
    skin_matrices(model_.asset.skins[0], model_matrices_, placed_, joint_matrices_);
    const std::chrono::duration<double, std::micro> elapsed = std::chrono::steady_clock::now() - start;
    evaluate_microseconds_ = 0.95 * evaluate_microseconds_ + 0.05 * elapsed.count();

    clock_ += seconds;
    event_log_.record(playback_.events(), model_.asset.skeleton, clock_);
    update_lines();
}

void Player::start_physics() {
    physics_.reset(); // a restart: the old world goes first
    std::optional<PhysicsMode> started = PhysicsMode::start(
        model_.asset.skeleton, pose_, {.size = size_, .meters_per_unit = meters_per_unit_, .facing = facing_});
    if (started) { // otherwise the model cannot react physically (no pelvis)
        physics_.emplace(*std::move(started));
    }
}

void Player::stop_physics() noexcept {
    physics_.reset();
    placed_ = {};
}

// At the top of the body: the head when there is one.
void Player::hit(float speed) {
    if (physics_) {
        const auto last = static_cast<anim::JointIndex>(model_.asset.skeleton.joint_count() - 1);
        physics_->hit(look_at_ ? look_at_->joint() : last, speed);
    }
}

void Player::knock_down() noexcept {
    hit(2.0f);
}

void Player::get_up() noexcept {
    if (physics_) {
        physics_->get_up();
    }
}

void Player::update_lines() {
    lines_.clear();
    const auto [contact_clip, contact_time] = playback_.dominant_clip();
    add_skeleton_lines({.skeleton = model_.asset.skeleton,
                        .model = model_matrices_,
                        .stiffness = pose_.stiffness(),
                        .contact_clip = contact_clip,
                        .contact_time = contact_time,
                        .placed = placed_},
                       lines_);
    if (look_at_ && controls_.look_at) {
        add_target_lines(look_at_->target(), 0.05f * size_, placed_, lines_);
    }
}

render::Camera show_player(render::Frame& frame, const Backdrop& backdrop, const PlayerLook& look, const Player& player,
                           const OrbitCamera& orbit) {
    backdrop.add_to(frame, std::exp2(std::round(std::log2(player.size() / 4.0f)))); // a power of two, about a quarter
    if (player.controls().show_mesh) {
        frame.add({.mesh = look.mesh, .material = look.material}, player.joint_matrices());
    }
    if (player.controls().show_skeleton) {
        frame.add_lines(player.lines());
    }
    render::Camera camera = render::camera_looking_at(orbit.position(), orbit.target);
    camera.vertical_fov = 0.8f;
    camera.z_near = player.size() * 0.01f;
    return camera;
}

} // namespace bytee::samples
