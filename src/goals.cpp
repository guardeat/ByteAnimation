#include <bytee/anim/goals.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace bytee::anim {

namespace {

template <class... Visitors_>
struct Overloaded : Visitors_... {
    using Visitors_::operator()...;
};

[[nodiscard]] Result<JointIndex> joint_named(const Skeleton& skeleton, std::string_view name, std::string_view goal) {
    const std::optional<JointIndex> joint = skeleton.find_joint(name);
    if (!joint) {
        return make_error(ErrorCode::InvalidArgument, "{} goal: unknown joint '{}'", goal, name);
    }
    return *joint;
}

// Moves `value` toward `target` with an exponential halflife (frame-rate independent).
[[nodiscard]] float follow(float value, float target, float halflife, float seconds) noexcept {
    if (halflife <= 0.0f) {
        return target;
    }
    const float keep = std::exp2(-seconds / halflife);
    return target + (value - target) * keep;
}

} // namespace

Result<TwoBoneGoal> two_bone_goal(const Skeleton& skeleton, std::string_view end_joint) {
    Result<TwoBoneChain> chain = find_two_bone_chain(skeleton, end_joint);
    if (!chain) {
        return std::unexpected{std::move(chain.error())};
    }
    return TwoBoneGoal{.chain = *chain, .target = {}};
}

Result<LookAtGoal> look_at_goal(const Skeleton& skeleton, std::string_view joint, math::Vec3 facing) {
    const Result<JointIndex> index = joint_named(skeleton, joint, "look-at");
    if (!index) {
        return std::unexpected{index.error()};
    }
    return LookAtGoal{.joint = *index, .target = {.forward = rest_local_axis(skeleton, *index, facing)}};
}

Result<FootPlacementGoal> foot_placement_goal(const Skeleton& skeleton, std::string_view pelvis,
                                              std::initializer_list<std::string_view> feet, GroundQuery ground) {
    const Result<JointIndex> pelvis_index = joint_named(skeleton, pelvis, "foot placement");
    if (!pelvis_index) {
        return std::unexpected{pelvis_index.error()};
    }
    FootPlacementGoal goal{.pelvis = *pelvis_index, .ground = std::move(ground)};
    for (const std::string_view foot : feet) {
        Result<TwoBoneChain> chain = find_two_bone_chain(skeleton, foot);
        if (!chain) {
            return std::unexpected{std::move(chain.error())};
        }
        goal.legs.push_back(*chain);
    }
    return goal;
}

Goals::Goals(const Skeleton& skeleton)
    : skeleton_(&skeleton) {}

GoalId Goals::add(Goal goal) {
    Entry entry{.goal = std::move(goal)};
    if (const FootPlacementGoal* feet = std::get_if<FootPlacementGoal>(&entry.goal)) {
        entry.foot.leg_offsets.assign(feet->legs.size(), 0.0f);
        entry.foot.feet.resize(feet->legs.size());
        entry.foot.normals.resize(feet->legs.size());
    }
    entries_.push_back(std::move(entry));
    model_.resize(skeleton_->joint_count());
    return GoalId{static_cast<std::uint32_t>(entries_.size() - 1)};
}

Goal& Goals::goal(GoalId id) noexcept {
    BYTEE_ANIM_ASSERT(id.index() < entries_.size(), "goal {} out of range [0, {})", id.index(), entries_.size());
    return entries_[id.index()].goal;
}

const Goal& Goals::goal(GoalId id) const noexcept {
    BYTEE_ANIM_ASSERT(id.index() < entries_.size(), "goal {} out of range [0, {})", id.index(), entries_.size());
    return entries_[id.index()].goal;
}

void Goals::set_enabled(GoalId id, bool enabled) noexcept {
    BYTEE_ANIM_ASSERT(id.index() < entries_.size(), "goal {} out of range [0, {})", id.index(), entries_.size());
    entries_[id.index()].enabled = enabled;
}

void Goals::apply(Pose& pose, float seconds) noexcept {
    if (entries_.empty()) {
        return;
    }
    const Skeleton& skeleton = *skeleton_;
    to_model(skeleton, pose, model_);
    for (Entry& entry : entries_) {
        if (!entry.enabled) {
            continue;
        }
        std::visit(
            Overloaded{
                [&](const TwoBoneGoal& goal) { solve_two_bone(skeleton, pose, model_, goal.chain, goal.target); },
                [&](const LookAtGoal& goal) { solve_look_at(skeleton, pose, model_, goal.joint, goal.target); },
                [&](FootPlacementGoal& goal) { apply_foot_placement(pose, goal, entry.foot, seconds); },
            },
            entry.goal);
    }
}

math::Vec3 Goals::knee_pole(const TwoBoneChain& leg, math::Vec3 knee_direction) const noexcept {
    // The knee's offset from the hip-ankle line: the animation's bend, unless the leg is (nearly) straight.
    const math::Vec3 hip = model_[leg.root].translation;
    const math::Vec3 knee = model_[leg.mid].translation;
    const math::Vec3 line = math::normalize_or(model_[leg.end].translation - hip, math::axis::y);
    const math::Vec3 bend = (knee - hip) - line * math::dot(knee - hip, line);
    return math::length(bend) > 0.01f * math::length(knee - hip) ? bend : knee_direction;
}

void Goals::apply_foot_placement(Pose& pose, FootPlacementGoal& goal, FootState& state, float seconds) noexcept {
    const Skeleton& skeleton = *skeleton_;
    const float weight = math::saturate(goal.weight);
    if (weight <= 0.0f || !goal.ground) {
        return;
    }
    const std::size_t legs = goal.legs.size();
    BYTEE_ANIM_ASSERT(legs == state.leg_offsets.size(), "foot placement legs changed after the goal was added");
    // The ground under each foot of the animation; feet over nothing keep their animated height.
    float lowest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < legs; ++i) {
        state.feet[i] = model_[goal.legs[i].end].translation;
        const std::optional<GroundHit> hit = goal.ground(state.feet[i]);
        const float height = hit ? hit->height : 0.0f;
        state.normals[i] = hit ? math::normalize_or(hit->normal, math::axis::y) : math::axis::y;
        state.leg_offsets[i] = follow(state.leg_offsets[i], height, goal.halflife, seconds);
        lowest = std::min(lowest, state.leg_offsets[i]);
    }
    if (legs == 0) {
        return;
    }
    // The pelvis follows the lowest foot (so every leg can reach), at most max_pelvis_drop down.
    state.pelvis_offset = std::max(lowest, -goal.max_pelvis_drop);
    translate_in_model(skeleton, pose, model_, goal.pelvis, math::Vec3{0.0f, state.pelvis_offset * weight, 0.0f});

    for (std::size_t i = 0; i < legs; ++i) {
        const math::Quat slope = goal.align_to_ground ? math::from_to(math::axis::y, state.normals[i]) : math::Quat{};
        solve_two_bone(skeleton, pose, model_, goal.legs[i],
                       {.target = state.feet[i] + math::Vec3{0.0f, state.leg_offsets[i], 0.0f},
                        .pole = knee_pole(goal.legs[i], goal.knee_direction),
                        .weight = weight,
                        .keep_end_rotation = true,
                        .end_rotation_offset = math::nlerp(math::Quat{}, slope, weight)});
    }
}

} // namespace bytee::anim
