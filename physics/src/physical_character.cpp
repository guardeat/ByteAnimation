#include <bytee/anim/physical_character.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::anim {

namespace {

// `joint` in model space, walking its ancestors (no buffer: only one joint is needed).
[[nodiscard]] math::Transform model_of(const Skeleton& skeleton, const Pose& pose, JointIndex joint) noexcept {
    math::Transform model = pose.local(joint);
    for (JointIndex up = skeleton.parent(joint); up != k_no_parent; up = skeleton.parent(up)) {
        model = pose.local(up) * model;
    }
    return model;
}

// Where a lying character gets up, and which way it faces: the placement that puts the root, as it was animated when
// the fall began (`fall_root`), over the lying root (`lying_root`, model space at `placement`): the same horizontal
// position and heading (the turn about world up), the placement's height kept.
struct Landing {
    math::Transform placement;
    Facing facing = Facing::Up;
};

[[nodiscard]] Landing landing(const math::Transform& lying_root, const math::Transform& fall_root,
                              const math::Transform& placement, float meters_per_unit, math::Vec3 forward) noexcept {
    // How the root turned since the fall began, in world space.
    const math::Quat turn = placement.rotation * lying_root.rotation * math::conjugate(fall_root.rotation);
    const math::Quat heading = math::swing_twist(math::normalize(turn), math::axis::y).twist;
    const math::Vec3 lying_position =
        placement.translation + placement.rotation * (lying_root.translation * meters_per_unit);
    math::Vec3 translation = lying_position - heading * (fall_root.translation * meters_per_unit);
    translation.y = placement.translation.y;
    const math::Vec3 facing = turn * forward; // turn includes the placement: model forward to world now
    return {.placement = {.translation = translation, .rotation = heading},
            .facing = facing.y >= 0.0f ? Facing::Up : Facing::Down};
}

} // namespace

Result<PhysicalCharacter> PhysicalCharacter::create(physics::World& world, const Skeleton& skeleton, const Pose& pose,
                                                    const math::Transform& placement,
                                                    const PhysicalCharacterOptions& options) {
    const Result<RagdollDesc> body = make_ragdoll_desc(skeleton, options.body);
    if (!body) {
        return std::unexpected{body.error()};
    }
    return create(world, skeleton, *body, pose, placement, options.reactions, options.layer);
}

Result<PhysicalCharacter> PhysicalCharacter::create(physics::World& world, const Skeleton& skeleton,
                                                    const RagdollDesc& body, const Pose& pose,
                                                    const math::Transform& placement, const ReactionOptions& options,
                                                    physics::Layer layer) {
    Result<detail::Ragdoll> ragdoll = detail::Ragdoll::create(world, skeleton, body, placement, pose, layer);
    if (!ragdoll) {
        return std::unexpected{std::move(ragdoll).error()};
    }
    return PhysicalCharacter{*std::move(ragdoll), placement, options};
}

PhysicalCharacter::PhysicalCharacter(detail::Ragdoll ragdoll, const math::Transform& placement,
                                     const ReactionOptions& options)
    : ragdoll_(std::move(ragdoll))
    , options_(options)
    , placement_(placement)
    , dips_(ragdoll_.skeleton().joint_count(), 0.0f)
    , depth_(ragdoll_.skeleton().joint_count(), 0)
    , target_(ragdoll_.skeleton())
    , lying_(ragdoll_.skeleton()) {
    const Skeleton& skeleton = ragdoll_.skeleton();
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const JointIndex parent = skeleton.parent(joint);
        depth_[joint] = parent == k_no_parent ? 0 : depth_[parent] + 1; // parents come first
    }
}

void PhysicalCharacter::hit(JointIndex joint, math::Vec3 impulse) noexcept {
    BYTEE_ANIM_ASSERT(joint < dips_.size(), "joint {} out of range [0, {})", joint, dips_.size());
    ragdoll_.add_impulse(joint, impulse);
    const bool knocks_down = math::length(impulse) >= options_.knock_down_speed * ragdoll_.mass();
    if (state_ == ReactionState::GettingUp && knocks_down) {
        fall(); // knocked back down: the ragdoll is free again, so the push carries on
        return;
    }
    if (state_ != ReactionState::Animated) {
        return; // falling or lying: only pushed; getting up: a light hit is absorbed by the get-up blend
    }
    if (knocks_down) {
        fall();
        return;
    }
    const float dip = 1.0f - std::clamp(options_.hit_stiffness, 0.0f, 1.0f);
    for (JointIndex other = 0; other < dips_.size(); ++other) {
        const float spread = std::pow(options_.hit_spread, static_cast<float>(distance(joint, other)));
        dips_[other] = std::max(dips_[other], dip * spread);
    }
}

void PhysicalCharacter::fall() noexcept {
    if (state_ != ReactionState::Animated && state_ != ReactionState::GettingUp) {
        return;
    }
    fall_root_ = model_of(skeleton(), target_, ragdoll_.part_joint(0));
    state_ = ReactionState::Falling;
    state_time_ = 0.0f;
    settled_time_ = 0.0f;
}

bool PhysicalCharacter::get_up() noexcept {
    if (state_ != ReactionState::Lying) {
        return false;
    }
    lying_ = target_;
    ragdoll_.read_pose(lying_, placement_);
    const Landing landed = landing(model_of(skeleton(), lying_, ragdoll_.part_joint(0)), fall_root_, placement_,
                                   ragdoll_.meters_per_unit(), ragdoll_.forward());
    placement_ = landed.placement;
    facing_ = landed.facing;
    ragdoll_.read_pose(lying_, placement_);      // the lying pose as seen from where the character gets up
    std::ranges::fill(lying_.stiffness(), 0.0f); // lying is limp, also when no Lying frame has relaxed it yet
    state_ = ReactionState::GettingUp;
    state_time_ = 0.0f;
    return true;
}

void PhysicalCharacter::update(const Pose& animated, float seconds) noexcept {
    state_time_ += seconds;
    target_ = animated;
    switch (state_) {
    case ReactionState::Animated: {
        const float recovered = options_.recovery_time > 0.0f ? seconds / options_.recovery_time : 1.0f;
        for (JointIndex joint = 0; joint < dips_.size(); ++joint) {
            target_.stiffness()[joint] *= 1.0f - dips_[joint]; // a hit counts fully for the frame it lands
            dips_[joint] = std::max(dips_[joint] - recovered, 0.0f);
        }
        break;
    }
    case ReactionState::Falling:
        for (float& stiffness : target_.stiffness()) {
            stiffness = std::min(stiffness, options_.fall_stiffness);
        }
        target_.stiffness()[ragdoll_.part_joint(0)] = 0.0f; // nothing holds the body up
        update_falling(seconds);
        break;
    case ReactionState::Lying:
        // Settled: every muscle relaxes (no motor keeps the bodies awake), so the ragdoll can sleep.
        std::ranges::fill(target_.stiffness(), 0.0f);
        if (options_.get_up_delay && state_time_ >= *options_.get_up_delay) {
            get_up();
        }
        break;
    case ReactionState::GettingUp: {
        const float progress =
            options_.get_up_time > 0.0f ? math::smoothstep(0.0f, options_.get_up_time, state_time_) : 1.0f;
        blend_poses(lying_, animated, progress, {}, target_); // stiffness rises from limp to the animation's
        ragdoll_.set_pose(target_, placement_);
        if (progress >= 1.0f) {
            state_ = ReactionState::Animated;
            state_time_ = 0.0f;
            std::ranges::fill(dips_, 0.0f);
        }
        break;
    }
    }
    ragdoll_.drive(target_, placement_);
}

void PhysicalCharacter::read_pose(Pose& out) const noexcept {
    out = target_;
    switch (state_) {
    case ReactionState::Animated:
        ragdoll_.read_pose(out, placement_);
        blend_poses(out, target_, 1.0f, target_.stiffness(), out); // held joints show the animation
        break;
    case ReactionState::Falling:
    case ReactionState::Lying: ragdoll_.read_pose(out, placement_); break;
    case ReactionState::GettingUp: break; // the blended pose the ragdoll was placed at
    }
}

float PhysicalCharacter::hit_factor(JointIndex joint) const noexcept {
    BYTEE_ANIM_ASSERT(joint < dips_.size(), "joint {} out of range [0, {})", joint, dips_.size());
    return 1.0f - dips_[joint];
}

void PhysicalCharacter::set_placement(const math::Transform& placement) noexcept {
    if (state_ == ReactionState::Animated) {
        placement_ = placement;
    }
}

// Joints between `a` and `b` along the skeleton (through their closest common ancestor).
std::size_t PhysicalCharacter::distance(JointIndex a, JointIndex b) const noexcept {
    JointIndex common = a;
    while (common != k_no_parent && common != b && !skeleton().is_ancestor(common, b)) {
        common = skeleton().parent(common);
    }
    if (common == k_no_parent) {
        return depth_[a] + depth_[b] + 1; // separate trees: farther than anything within one
    }
    return depth_[a] + depth_[b] - 2 * depth_[common];
}

void PhysicalCharacter::update_falling(float seconds) noexcept {
    settled_time_ = ragdoll_.max_speed() < options_.settle_speed ? settled_time_ + seconds : 0.0f;
    if (settled_time_ >= options_.settle_time) {
        lie_down();
    }
}

void PhysicalCharacter::lie_down() noexcept {
    lying_ = target_;
    ragdoll_.read_pose(lying_, placement_);
    facing_ = landing(model_of(skeleton(), lying_, ragdoll_.part_joint(0)), fall_root_, placement_,
                      ragdoll_.meters_per_unit(), ragdoll_.forward())
                  .facing;
    state_ = ReactionState::Lying;
    state_time_ = 0.0f;
}

} // namespace bytee::anim
