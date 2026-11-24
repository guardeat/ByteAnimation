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
    FootPlacementGoal goal{.pelvis = *pelvis_index, .legs = {}, .settings = {.ground = std::move(ground)}};
    for (const std::string_view foot : feet) {
        Result<TwoBoneChain> chain = find_two_bone_chain(skeleton, foot);
        if (!chain) {
            return std::unexpected{std::move(chain.error())};
        }
        goal.legs.push_back(*chain);
    }
    return goal;
}

Goals::FootPlacement::FootPlacement(FootPlacementGoal goal_)
    : goal(std::move(goal_))
    , leg_offsets(goal.legs.size(), 0.0f)
    , feet(goal.legs.size())
    , normals(goal.legs.size()) {}

Goals::Goals(const Skeleton& skeleton)
    : skeleton_(&skeleton)
    , model_(skeleton.joint_count()) {}

GoalId Goals::add(Goal goal) {
    Entry entry = std::visit(Overloaded{
                                 [](TwoBoneGoal& two_bone) { return Entry{.goal = std::move(two_bone)}; },
                                 [](LookAtGoal& look_at) { return Entry{.goal = std::move(look_at)}; },
                                 [](FootPlacementGoal& feet) { return Entry{.goal = FootPlacement{std::move(feet)}}; },
                             },
                             goal);
    entries_.push_back(std::move(entry));
    return GoalId{static_cast<std::uint32_t>(entries_.size() - 1)};
}

Goals::Entry& Goals::entry(GoalId id) noexcept {
    BYTEE_ANIM_ASSERT(id.is_valid() && id.index() < entries_.size(), "goal {} out of range [0, {})",
                      id.is_valid() ? id.index() : 0u, entries_.size());
    return entries_[id.index()];
}

template <class Kind_>
Kind_& Goals::kind(GoalId id) noexcept {
    Kind_* found = std::get_if<Kind_>(&entry(id).goal);
    BYTEE_ANIM_ASSERT(found != nullptr, "goal {} is of another kind", id.index());
    return *found;
}

TwoBoneTarget& Goals::two_bone(GoalId id) noexcept {
    return kind<TwoBoneGoal>(id).target;
}

LookAtTarget& Goals::look_at(GoalId id) noexcept {
    return kind<LookAtGoal>(id).target;
}

FootPlacementSettings& Goals::foot_placement(GoalId id) noexcept {
    return kind<FootPlacement>(id).goal.settings;
}

void Goals::set_enabled(GoalId id, bool enabled) noexcept {
    entry(id).enabled = enabled;
}

void Goals::apply(Pose& pose, float seconds) noexcept {
    if (entries_.empty()) {
        return;
    }
    const Skeleton& skeleton = *skeleton_;
    to_model(skeleton, pose, model_);
    solved_ = true;
    for (Entry& entry : entries_) {
        if (!entry.enabled) {
            continue;
        }
        std::visit(
            Overloaded{
                [&](const TwoBoneGoal& goal) { solve_two_bone(skeleton, pose, model_, goal.chain, goal.target); },
                [&](const LookAtGoal& goal) { solve_look_at(skeleton, pose, model_, goal.joint, goal.target); },
                [&](FootPlacement& feet) { apply_foot_placement(pose, feet, seconds); },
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

void Goals::apply_foot_placement(Pose& pose, FootPlacement& state, float seconds) noexcept {
    const Skeleton& skeleton = *skeleton_;
    const FootPlacementGoal& goal = state.goal;
    const FootPlacementSettings& settings = goal.settings;
    const float weight = math::saturate(settings.weight);
    if (weight <= 0.0f || !settings.ground) {
        return;
    }
    const std::size_t legs = goal.legs.size();
    // The ground under each foot of the animation; feet over nothing keep their animated height.
    float lowest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < legs; ++i) {
        state.feet[i] = model_[goal.legs[i].end].translation;
        const std::optional<GroundHit> hit = settings.ground(state.feet[i]);
        const float height = hit ? hit->height : 0.0f;
        state.normals[i] = hit ? math::normalize_or(hit->normal, math::axis::y) : math::axis::y;
        state.leg_offsets[i] = follow(state.leg_offsets[i], height, settings.halflife, seconds);
        lowest = std::min(lowest, state.leg_offsets[i]);
    }
    if (legs == 0) {
        return;
    }
    // The pelvis follows the lowest foot (so every leg can reach), at most max_pelvis_drop down.
    state.pelvis_offset = std::max(lowest, -settings.max_pelvis_drop);
    translate_in_model(skeleton, pose, model_, goal.pelvis, math::Vec3{0.0f, state.pelvis_offset * weight, 0.0f});

    for (std::size_t i = 0; i < legs; ++i) {
        const math::Quat slope =
            settings.align_to_ground ? math::from_to(math::axis::y, state.normals[i]) : math::Quat{};
        solve_two_bone(skeleton, pose, model_, goal.legs[i],
                       {.target = state.feet[i] + math::Vec3{0.0f, state.leg_offsets[i], 0.0f},
                        .pole = knee_pole(goal.legs[i], settings.knee_direction),
                        .weight = weight,
                        .keep_end_rotation = true,
                        .end_rotation_offset = math::nlerp(math::Quat{}, slope, weight)});
    }
}

} // namespace bytee::anim
