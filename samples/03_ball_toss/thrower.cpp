#include "thrower.hpp"

#include <bytee/anim/goals.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/samples/model_info.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>
#include <utility>

namespace bytee::samples {

namespace {

constexpr float k_radius = 0.3f;              // meters: the thrower's footprint against walls
constexpr float k_height = 1.6f;              // meters: its controller's capsule
constexpr float k_turn_rate = 7.0f;           // radians per second the legs turn
constexpr float k_backward_angle = 1.9f;      // radians between movement and aim beyond which the legs walk backward
constexpr float k_max_twist = 1.2f;           // radians the torso turns from the legs before the feet follow
constexpr float k_wind_up_time = 0.8f;        // seconds to a full charge
constexpr float k_follow_through_time = 0.3f; // seconds the arm stays out after a throw

// The upper body's layer: every joint from the spine up (CesiumMan: Skeleton_torso_joint_2 and below it).
std::vector<float> subtree_weights(const anim::Skeleton& skeleton, anim::JointIndex root) {
    std::vector<float> weights(skeleton.joint_count(), 0.0f);
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        weights[joint] = joint == root || skeleton.is_ancestor(root, joint) ? 1.0f : 0.0f;
    }
    return weights;
}

std::vector<float> arm_weights(const anim::Skeleton& skeleton) {
    std::vector<float> weights(skeleton.joint_count(), 0.0f);
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        weights[joint] = skeleton.name(joint).find("arm") != std::string_view::npos ? 1.0f : 0.0f;
    }
    return weights;
}

std::optional<anim::GoalId> add_look_goal(anim::Character& animator, const Species& species,
                                          std::optional<anim::JointIndex> joint, float max_angle) {
    if (!joint) {
        return std::nullopt;
    }
    anim::Result<anim::LookAtGoal> goal =
        anim::look_at_goal(species.skeleton(), species.skeleton().name(*joint), species.facing);
    if (!goal) {
        return std::nullopt;
    }
    goal->target.max_angle = max_angle;
    return animator.goals().add(*std::move(goal));
}

} // namespace

std::unique_ptr<Thrower> Thrower::create(const Species& species, Playground& level, math::Vec3 position) {
    auto thrower = std::make_unique<Thrower>(species, level, position);
    thrower->body_ = PhysicalBody::create(species, level.world(), level.character_layer(), thrower->animator_.pose(),
                                          position, 0.0f, {.knock_down_speed = 0.9f, .get_up_delay = 1.0f});
    thrower->mover_ = Mover::create(level, position, k_radius, k_height);
    return thrower->body_ && thrower->mover_ ? std::move(thrower) : nullptr;
}

Thrower::Thrower(const Species& species, const Playground& level, math::Vec3 position)
    : species_(&species)
    , animator_(species.skeleton())
    , arm_joints_(arm_weights(species.skeleton()))
    , level_(&level)
    , animated_(species.skeleton())
    , position_(position) {
    const anim::Skeleton& skeleton = species.skeleton();
    const anim::Clip& walk = species.clip("Walk");
    static_cast<void>(animator_.play(walk));

    joints_.spine = joint_containing(skeleton, "torso_joint_2").value_or(0);
    anim::MotionBuilder m{skeleton};
    if (anim::Result<anim::Program> still = m.compile(m.clip(walk, {.speed = 0.0f}))) {
        arms_still_ = std::make_unique<anim::Program>(*std::move(still));
        anim::Result<anim::LayerId> layer =
            animator_.add_layer("upper body", *arms_still_, {.mask = subtree_weights(skeleton, joints_.spine)});
        if (layer) {
            upper_layer_ = *layer;
        }
    }

    // The feet first: the pelvis settles to the lower foot before the torso aims and the arm reaches.
    const std::optional<anim::JointIndex> pelvis = joint_containing(skeleton, "torso_joint_1");
    const std::optional<anim::JointIndex> left = joint_containing(skeleton, "leg_joint_L_3");
    const std::optional<anim::JointIndex> right = joint_containing(skeleton, "leg_joint_R_3");
    if (pelvis && left && right) {
        anim::Result<anim::FootPlacementGoal> feet =
            anim::foot_placement_goal(skeleton, skeleton.name(*pelvis), {skeleton.name(*left), skeleton.name(*right)},
                                      [this](math::Vec3 point) { return ground_in_model(point); });
        if (feet) {
            feet->settings.knee_direction = species.facing;
            goals_.feet = animator_.goals().add(*std::move(feet));
        }
    }
    // The torso turns in three parts, so no single joint twists far; the arm's IK comes last, after the torso.
    goals_.spine = add_look_goal(animator_, species, joints_.spine, 0.45f);
    goals_.chest = add_look_goal(animator_, species, joint_containing(skeleton, "torso_joint_3"), 0.55f);
    goals_.head = add_look_goal(animator_, species, head_joint(skeleton), 0.8f);
    if (const std::optional<anim::JointIndex> hand = joint_containing(skeleton, "arm_joint_r__3_")) {
        anim::Result<anim::TwoBoneGoal> goal = anim::two_bone_goal(skeleton, skeleton.name(*hand));
        if (goal) {
            joints_.hand = *hand;
            joints_.shoulder = goal->chain.root;
            goal->target.keep_end_rotation = false;
            goal->target.weight = 0.0f;
            goals_.hand = animator_.goals().add(*std::move(goal));
        }
    }
    animator_.update(0.0f);
    std::vector<math::Mat4> model(skeleton.joint_count());
    anim::to_model_matrices(skeleton, animator_.pose(), model);
    if (goals_.hand) {
        const anim::JointIndex elbow = skeleton.parent(joints_.hand);
        joints_.arm_length = math::distance(model[joints_.shoulder].columns[3].xyz(), model[elbow].columns[3].xyz()) +
                             math::distance(model[elbow].columns[3].xyz(), model[joints_.hand].columns[3].xyz());
    }
}

std::optional<BallThrow> Thrower::update(float seconds, const ThrowerInput& input, float camera_yaw, math::Vec3 aim,
                                         const ThrowerOptions& options) {
    aim_ = aim;
    std::optional<BallThrow> thrown;
    if (goals_.feet) { // standing: feet on the level; down: the body is the simulation's
        animator_.goals().foot_placement(*goals_.feet).weight = body_->is_up() ? 1.0f : 0.0f;
    }
    if (body_->is_up()) {
        move(seconds, input, camera_yaw);
        aim_upper_body(options);
        thrown = throw_arm(seconds, input);
    } else { // knocked down: the physics owns the body; the feet follow it, to pick up where it lands
        position_ = level_->on_ground(body_->position());
        mover_->place(position_);
        legs_heading_ = body_->heading();
        velocity_ = {};
        charge_ = 0.0f;
        since_release_.reset();
        animator_.set_playback_rate(0.0f);
    }
    animator_.update(seconds);
    animated_ = animator_.pose();
    if (options.loose_arms) {
        for (anim::JointIndex joint = 0; joint < arm_joints_.size(); ++joint) {
            animated_.stiffness()[joint] *= 1.0f - 0.95f * arm_joints_[joint];
        }
    }
    body_->drive(animated_, position_, legs_heading_, seconds);
    return thrown;
}

// The legs: face the movement (or walk backward away from the aim); standing still, turn only once the torso cannot
// twist further. The walk clip plays at the pace of the movement.
void Thrower::move(float seconds, const ThrowerInput& input, float camera_yaw) {
    const math::Vec3 forward{std::sin(camera_yaw), 0.0f, std::cos(camera_yaw)};
    const math::Vec3 right = math::cross(forward, math::axis::y);
    const math::Vec2 move = math::length(input.move) > 1.0f ? math::normalize(input.move) : input.move;
    const math::Vec3 wanted_velocity = (right * move.x + forward * move.y) * (input.run ? k_run_speed : k_walk_speed);
    velocity_ = math::lerp(velocity_, wanted_velocity, 1.0f - std::exp(-10.0f * seconds));
    mover_->move(velocity_, seconds);
    const math::Vec3 moved = mover_->position();
    if (seconds > 0.0f) { // what a wall took away is gone: the legs follow the slide
        const math::Vec3 step = (moved - position_) / seconds;
        velocity_ = {step.x, 0.0f, step.z};
    }
    position_ = moved;

    const float aim_heading = std::atan2(aim_.x, aim_.z);
    const float speed = math::length(velocity_);
    float wanted_heading = legs_heading_;
    float pace = 0.0f;
    if (speed > 0.2f) {
        const float move_heading = std::atan2(velocity_.x, velocity_.z);
        const bool backward = std::abs(math::wrap_angle(move_heading - aim_heading)) > k_backward_angle;
        wanted_heading = backward ? move_heading + std::numbers::pi_v<float> : move_heading;
        pace = (backward ? -speed : speed) / k_walk_speed;
        turning_ = false;
    } else {
        const float twist = math::wrap_angle(aim_heading - legs_heading_);
        turning_ = turning_ ? std::abs(twist) > 0.1f : std::abs(twist) > k_max_twist;
        if (turning_) {
            wanted_heading = aim_heading;
            pace = 0.6f; // small steps while turning on the spot
        }
    }
    const float turn = math::wrap_angle(wanted_heading - legs_heading_);
    legs_heading_ = math::wrap_angle(legs_heading_ + std::clamp(turn, -k_turn_rate * seconds, k_turn_rate * seconds));
    animator_.set_playback_rate(pace);
}

// The upper body: the layer keeps the arms out of the walk; the spine, chest and head look along the aim.
void Thrower::aim_upper_body(const ThrowerOptions& options) {
    if (upper_layer_) {
        animator_.set_layer_weight(*upper_layer_, options.upper_body_layer ? 1.0f : 0.0f);
    }
    const math::Transform to_world = placement();
    const math::Vec3 aim_point = position_ + math::Vec3{0.0f, 1.4f, 0.0f} + aim_ * 10.0f;
    const math::Vec3 target = math::transform_point(math::inverse(to_world), aim_point);
    for (const std::optional<anim::GoalId>& goal : {goals_.spine, goals_.chest, goals_.head}) {
        if (goal) {
            animator_.goals().set_enabled(*goal, options.torso_follows_aim);
            animator_.goals().look_at(*goal).target = target;
        }
    }
}

// The right arm: held back and up while winding up, swept forward along the aim on release, then relaxed.
std::optional<BallThrow> Thrower::throw_arm(float seconds, const ThrowerInput& input) {
    std::optional<BallThrow> thrown;
    if (input.heavy && !since_release_) {
        charge_ = 0.5f;
        thrown = aimed_throw(BallKind::Heavy);
        charge_ = 0.0f;
        since_release_ = 0.0f;
    } else if (input.charge) {
        charge_ = std::min(charge_ + seconds / k_wind_up_time, 1.0f);
    } else if (charge_ > 0.0f) {
        thrown = aimed_throw(BallKind::Light);
        charge_ = 0.0f;
        since_release_ = 0.0f;
    }
    if (since_release_) {
        *since_release_ += seconds;
        if (*since_release_ > k_follow_through_time) {
            since_release_.reset();
        }
    }
    if (!goals_.hand) {
        return thrown;
    }
    const math::Vec3 shoulder = body_->joint_position(joints_.shoulder);
    const float reach = joints_.arm_length * species_->scale;
    math::Vec3 hand = shoulder;
    float weight = 0.0f;
    if (charge_ > 0.0f) {
        hand = shoulder + (math::Vec3{0.0f, 0.35f, 0.0f} - aim_ * 0.6f) * reach;
        weight = math::smoothstep(0.0f, 0.25f, charge_);
    } else if (since_release_) {
        hand = shoulder + aim_ * (0.95f * reach);
        weight = 1.0f - *since_release_ / k_follow_through_time;
    }
    anim::TwoBoneTarget& target = animator_.goals().two_bone(*goals_.hand);
    target.target = math::transform_point(math::inverse(placement()), hand);
    target.weight = weight;
    return thrown;
}

BallThrow Thrower::aimed_throw(BallKind kind) const noexcept {
    const math::Vec3 direction = math::normalize(aim_ + math::Vec3{0.0f, 0.25f, 0.0f}); // a little lob
    const math::Vec3 side = math::normalize(math::cross(direction, math::axis::y));
    const bool heavy = kind == BallKind::Heavy;
    const float speed = heavy ? 8.0f : 6.0f + 8.0f * charge_; // m/s
    // In front of the chest, a little to the throwing side: clear of the thrower's own body.
    const math::Vec3 start = position_ + math::Vec3{0.0f, 1.45f, 0.0f} + side * 0.2f + direction * 0.6f;
    return {.kind = kind, .position = start, .velocity = direction * speed + velocity_};
}

math::Transform Thrower::placement() const noexcept {
    return species_->placement(position_, legs_heading_);
}

std::optional<anim::GroundHit> Thrower::ground_in_model(math::Vec3 model_point) const {
    const math::Transform to_world = placement();
    const std::optional<physics::Hit> ground = level_->ground_below(math::transform_point(to_world, model_point));
    if (!ground) {
        return std::nullopt;
    }
    return anim::GroundHit{.height = (ground->point.y - to_world.translation.y) / to_world.scale.y,
                           .normal = math::conjugate(to_world.rotation) * ground->normal};
}

} // namespace bytee::samples
