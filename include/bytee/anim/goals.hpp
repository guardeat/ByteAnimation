#pragma once

// Goals: declarative IK applied after the animation — "this hand on that handle", "look at the camera", "feet on the
// ground". Each frame, update a goal's target and weight; Goals::apply (or Character::update) solves them in order.
//
//   anim::Goals goals{skeleton};
//   const anim::GoalId look = goals.add(*anim::look_at_goal(skeleton, "head"));
//   const anim::GoalId feet = goals.add(*anim::foot_placement_goal(skeleton, "hips", {"left_foot", "right_foot"},
//                                                                  [&](math::Vec3 p) { return terrain.hit(p); }));
//   // every frame:
//   std::get<anim::LookAtGoal>(goals.goal(look)).target.target = camera_position;
//   goals.apply(pose, dt);
//
// All positions are in model space (the skeleton's root space; converting from world space is the caller's job).

#include <bytee/anim/error.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/ik.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/scalar.hpp>

#include <functional>
#include <initializer_list>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

namespace bytee::anim {

// Reach a point with the end of a two-bone chain (a hand on a handle, a foot on a pedal).
struct TwoBoneGoal {
    TwoBoneChain chain;
    TwoBoneTarget target;
};

// Point a joint's axis at a target (a head, the eyes, a weapon).
struct LookAtGoal {
    JointIndex joint = 0;
    LookAtTarget target;
};

// The ground under a position: its height and surface normal (model space).
struct GroundHit {
    float height = 0.0f;
    math::Vec3 normal{0.0f, 1.0f, 0.0f};
};

// Asked for the ground under a foot (model space); nothing where there is no ground.
using GroundQuery = std::function<std::optional<GroundHit>(math::Vec3 position)>;

// Keep feet on uneven ground: the animation's feet are moved up or down by the ground height under them (the
// animation's own ground is y = 0), the pelvis follows the lowest foot so every leg can reach, and feet turn with the
// ground's slope. Changes are smoothed over time, so steps and slopes do not snap.
struct FootPlacementGoal {
    JointIndex pelvis = 0;
    std::vector<TwoBoneChain> legs; // fixed once the goal is added

    GroundQuery ground;
    float weight = 1.0f;
    bool align_to_ground = true;
    // Where knees bend when the animated leg is (nearly) straight (model space; the character's forward). Bent legs
    // keep bending the way the animation bends them.
    math::Vec3 knee_direction{0.0f, 0.0f, 1.0f};
    float max_pelvis_drop = std::numeric_limits<float>::infinity(); // model units
    float halflife = 0.08f; // seconds until half of a ground height change is followed
};

using Goal = std::variant<TwoBoneGoal, LookAtGoal, FootPlacementGoal>;

// Goals by joint name. ErrorCode::InvalidArgument for unknown joints or chains without two ancestors.
[[nodiscard]] Result<TwoBoneGoal> two_bone_goal(const Skeleton& skeleton, std::string_view end_joint);
// `facing` is the model-space direction the joint looks along in the rest pose (the character's forward); the goal's
// forward axis is that direction in the joint's own frame.
[[nodiscard]] Result<LookAtGoal> look_at_goal(const Skeleton& skeleton, std::string_view joint,
                                              math::Vec3 facing = math::axis::z);
[[nodiscard]] Result<FootPlacementGoal> foot_placement_goal(const Skeleton& skeleton, std::string_view pelvis,
                                                            std::initializer_list<std::string_view> feet,
                                                            GroundQuery ground);

// A set of goals solved in order of addition, with the state goals need between frames (foot placement smoothing).
class Goals {
private:
    struct FootState {
        float pelvis_offset = 0.0f;
        std::vector<float> leg_offsets;  // smoothed ground height under each foot
        std::vector<math::Vec3> feet;    // scratch: each foot's animated position
        std::vector<math::Vec3> normals; // scratch: the ground normal under it
    };
    struct Entry {
        Goal goal;
        FootState foot;
        bool enabled = true;
    };

    const Skeleton* skeleton_;
    std::vector<Entry> entries_;
    std::vector<math::Transform> model_;

public:
    explicit Goals(const Skeleton& skeleton);

    // Adds a goal for this skeleton (joint indices in range; asserted).
    GoalId add(Goal goal); // the id may be dropped: a goal set up once needs no handle
    // The goal, to update its target or weight (the kind stays the one added).
    [[nodiscard]] Goal& goal(GoalId id) noexcept;
    [[nodiscard]] const Goal& goal(GoalId id) const noexcept;
    void set_enabled(GoalId id, bool enabled) noexcept;
    [[nodiscard]] std::size_t size() const noexcept { return entries_.size(); }

    // Solves every enabled goal on `pose`, in order; `seconds` drives foot placement smoothing. No allocation.
    void apply(Pose& pose, float seconds) noexcept;

    // Model transforms of the pose after the last apply() (empty before, or without goals).
    [[nodiscard]] std::span<const math::Transform> model() const noexcept { return model_; }

private:
    void apply_foot_placement(Pose& pose, FootPlacementGoal& goal, FootState& state, float seconds) noexcept;
    [[nodiscard]] math::Vec3 knee_pole(const TwoBoneChain& leg, math::Vec3 knee_direction) const noexcept;
};

} // namespace bytee::anim
