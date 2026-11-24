#include "hunter.hpp"

#include "model_info.hpp"
#include "skinning.hpp"

#include <bytee/anim/goals.hpp>

#include <algorithm>
#include <cmath>
#include <string_view>

namespace bytee::samples {

namespace {

constexpr float k_gun_half_length = 0.34f; // meters (the box in game.cpp)

// The right hand: CesiumMan's name for it, or a joint called like one.
std::optional<anim::JointIndex> find_right_hand(const anim::Skeleton& skeleton) {
    // Lowercase: joint_containing ignores case by lowering the joint names.
    for (const std::string_view name : {"skeleton_arm_joint_r__3_", "righthand", "hand_r", "r_hand"}) {
        if (const std::optional<anim::JointIndex> joint = joint_containing(skeleton, name)) {
            return joint;
        }
    }
    return std::nullopt;
}

} // namespace

Hunter::Hunter(const Species& species)
    : species_(&species)
    , animator_(species.skeleton())
    , model_(species.skeleton().joint_count())
    , joints_(species.model.asset.skins[0].joints.size()) {
    const anim::Skeleton& skeleton = species.skeleton();
    (void)animator_.play(species.clip("Walk"));
    if (const std::optional<anim::JointIndex> hand = find_right_hand(skeleton)) {
        anim::Result<anim::TwoBoneGoal> goal = anim::two_bone_goal(skeleton, skeleton.name(*hand));
        if (goal) {
            hand_ = *hand;
            shoulder_ = goal->chain.root;
            goal->target.keep_end_rotation = false;
            aim_goal_ = animator_.add_goal(*std::move(goal));
        }
    }
    animator_.update(0.0f);
    anim::to_model_matrices(skeleton, animator_.pose(), model_);
    if (aim_goal_) {
        const anim::JointIndex elbow = skeleton.parent(hand_);
        arm_length_ = math::distance(model_[shoulder_].columns[3].xyz(), model_[elbow].columns[3].xyz()) +
                      math::distance(model_[elbow].columns[3].xyz(), model_[hand_].columns[3].xyz());
    }
    update(0.0f, {}, 0.0f, aim_);
}

void Hunter::update(float seconds, const HunterInput& input, float heading, math::Vec3 aim) {
    heading_ = heading;
    aim_ = aim;
    const math::Vec3 forward{std::sin(heading), 0.0f, std::cos(heading)};
    const math::Vec3 right = math::cross(forward, math::axis::y);
    const math::Vec2 move = math::length(input.move) > 1.0f ? math::normalize(input.move) : input.move;
    const float speed = input.run ? k_run_speed : k_walk_speed;
    position_ += (right * move.x + forward * move.y) * (speed * seconds);

    // The walk clip at the pace of the movement: backward steps play it backward, standing still freezes it.
    const float pace = math::length(move) * speed / k_walk_speed;
    animator_.set_playback_rate(move.y < -0.1f ? -pace : pace);

    const math::Transform placement = species_->placement(position_, heading_);
    if (aim_goal_) {
        // Reach most of the arm's length along the aim, from the shoulder (model space).
        const math::Vec3 aim_model = math::conjugate(placement.rotation) * aim;
        const math::Vec3 shoulder = model_[shoulder_].columns[3].xyz();
        std::get<anim::TwoBoneGoal>(animator_.goal(*aim_goal_)).target.target =
            shoulder + aim_model * (0.92f * arm_length_);
    }
    animator_.update(seconds);
    placed_ = math::to_mat4(placement);
    anim::to_model_matrices(species_->skeleton(), animator_.pose(), model_);
    skin_matrices(species_->model.asset.skins[0], model_, placed_, joints_);
}

math::Vec3 Hunter::hand() const noexcept {
    if (aim_goal_) {
        return math::transform_point(placed_, model_[hand_].columns[3].xyz());
    }
    return position_ + math::Vec3{0.0f, 1.2f, 0.0f}; // no arm to hold it: at chest height
}

math::Mat4 Hunter::gun() const noexcept {
    const math::Quat along = math::from_to(math::axis::z, aim_);
    return math::to_mat4({.translation = hand() + aim_ * (k_gun_half_length - 0.04f), .rotation = along});
}

math::Vec3 Hunter::muzzle() const noexcept {
    return hand() + aim_ * (2.0f * k_gun_half_length - 0.04f);
}

} // namespace bytee::samples
