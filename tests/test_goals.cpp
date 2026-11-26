// goals.hpp: goal constructors, a goal set solved in order, foot placement, and goals on a Character.

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/goals.hpp>

#include <doctest/doctest.h>

#include <utility>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;
using bytee::tests::model_of;
using math::Vec3;

namespace {

// Ground at `left` height under x > 0 (the left foot), `right` under x < 0, tilted by `slope` (a normal).
anim::GroundQuery steps(float left, float right, Vec3 slope = math::axis::y) {
    return [=](Vec3 position) -> std::optional<anim::GroundHit> {
        return anim::GroundHit{position.x > 0.0f ? left : right, slope};
    };
}

} // namespace

TEST_CASE("Goal constructors resolve joints by name") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Result<anim::TwoBoneGoal> arm = anim::two_bone_goal(skeleton, "left_foot");
    REQUIRE(arm.has_value());
    CHECK(arm->chain.root == joint(skeleton, "left_leg"));
    const anim::Result<anim::LookAtGoal> look = anim::look_at_goal(skeleton, "head");
    REQUIRE(look.has_value());
    CHECK(math::approx_equal(look->target.forward, math::axis::z));
    const anim::Result<anim::FootPlacementGoal> feet =
        anim::foot_placement_goal(skeleton, "hips", {"left_foot", "right_foot"}, steps(0, 0));
    REQUIRE(feet.has_value());
    CHECK(feet->legs.size() == 2);
    CHECK(anim::look_at_goal(skeleton, "eye").error().message == "look-at goal: unknown joint 'eye'");
    CHECK(anim::foot_placement_goal(skeleton, "pelvis", {"left_foot"}, {}).error().message ==
          "foot placement goal: unknown joint 'pelvis'");
    CHECK_FALSE(anim::foot_placement_goal(skeleton, "hips", {"spine"}, {}).has_value());
    // Every refusal is an InvalidArgument.
    CHECK(anim::two_bone_goal(skeleton, "spine").error().code == anim::ErrorCode::InvalidArgument);
    CHECK(anim::look_at_goal(skeleton, "eye").error().code == anim::ErrorCode::InvalidArgument);
    CHECK(anim::foot_placement_goal(skeleton, "hips", {"spine"}, {}).error().code == anim::ErrorCode::InvalidArgument);
}

TEST_CASE("two_bone and foot_placement hand out the settings added, and changing them changes the result") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex left = joint(skeleton, "left_foot");
    const anim::JointIndex hips = joint(skeleton, "hips");
    anim::Goals goals{skeleton};
    anim::TwoBoneGoal reach = *anim::two_bone_goal(skeleton, "left_foot");
    reach.target.target = Vec3{0.1f, 0.4f, 0.3f};
    const anim::GoalId reach_id = goals.add(reach);
    CHECK(goals.two_bone(reach_id).target == Vec3{0.1f, 0.4f, 0.3f});
    goals.two_bone(reach_id).target = Vec3{0.2f, 0.3f, 0.1f};
    anim::Pose pose{skeleton};
    goals.apply(pose, 0.02f);
    CHECK(math::approx_equal(model_of(skeleton, pose)[left].translation, Vec3{0.2f, 0.3f, 0.1f}, 1e-4f));

    anim::FootPlacementGoal feet =
        *anim::foot_placement_goal(skeleton, "hips", {"left_foot", "right_foot"}, steps(0.2f, 0.2f));
    feet.settings.halflife = 0.0f; // follow at once
    anim::Goals placement{skeleton};
    const anim::GoalId feet_id = placement.add(std::move(feet));
    anim::FootPlacementSettings& settings = placement.foot_placement(feet_id);
    CHECK(settings.halflife == 0.0f);
    CHECK(settings.weight == 1.0f);
    const auto hips_height = [&] {
        anim::Pose placed{skeleton};
        placement.apply(placed, 0.02f);
        return model_of(skeleton, placed)[hips].translation.y;
    };
    CHECK(hips_height() == doctest::Approx(1.2f)); // the ground added: 0.2 high
    settings.ground = steps(0.1f, 0.1f);
    CHECK(hips_height() == doctest::Approx(1.1f)); // the ground set afterwards
    settings.weight = 0.0f;
    CHECK(hips_height() == doctest::Approx(1.0f)); // off: the animation's own height
}

TEST_CASE("A goal set solves its goals in order; goals can be updated and disabled") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Goals goals{skeleton};
    CHECK(goals.model().empty());
    anim::TwoBoneGoal reach = *anim::two_bone_goal(skeleton, "left_foot");
    reach.target.target = Vec3{0.1f, 0.4f, 0.3f};
    const anim::GoalId reach_id = goals.add(reach);
    const anim::GoalId look_id = goals.add(*anim::look_at_goal(skeleton, "head"));
    CHECK(goals.size() == 2);
    goals.look_at(look_id).target = Vec3{5, 1.65f, 0};

    anim::Pose pose{skeleton};
    goals.apply(pose, 0.016f);
    const std::vector<math::Transform> model = model_of(skeleton, pose);
    CHECK(math::approx_equal(model[joint(skeleton, "left_foot")].translation, Vec3{0.1f, 0.4f, 0.3f}, 1e-4f));
    CHECK(math::approx_equal(model[joint(skeleton, "head")].rotation * math::axis::z, math::axis::x, 1e-4f));
    CHECK(goals.model().size() == skeleton.joint_count());

    goals.set_enabled(reach_id, false);
    goals.set_enabled(look_id, false);
    anim::Pose untouched{skeleton};
    goals.apply(untouched, 0.016f);
    CHECK(math::approx_equal(model_of(skeleton, untouched)[joint(skeleton, "left_foot")].translation,
                             Vec3{0.1f, 0.1f, 0}));
}

TEST_CASE("Foot placement: feet follow the ground, the pelvis the lowest foot, feet turn with the slope") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex left = joint(skeleton, "left_foot");
    const anim::JointIndex right = joint(skeleton, "right_foot");
    const anim::JointIndex hips = joint(skeleton, "hips");
    const auto placed = [&](anim::GroundQuery ground, float halflife = 0.0f, int frames = 1) {
        anim::Goals goals{skeleton};
        anim::FootPlacementGoal feet =
            *anim::foot_placement_goal(skeleton, "hips", {"left_foot", "right_foot"}, std::move(ground));
        feet.settings.halflife = halflife;
        goals.add(std::move(feet));
        anim::Pose pose{skeleton};
        for (int frame = 0; frame < frames; ++frame) {
            pose.reset_to_rest(skeleton);
            goals.apply(pose, 0.02f);
        }
        return model_of(skeleton, pose);
    };

    // Both feet on a 0.2 high floor: everything rises by 0.2.
    std::vector<math::Transform> model = placed(steps(0.2f, 0.2f));
    CHECK(math::approx_equal(model[hips].translation, Vec3{0, 1.2f, 0}, 1e-4f));
    CHECK(math::approx_equal(model[left].translation, Vec3{0.1f, 0.3f, 0}, 1e-4f));

    // A step: the left foot stays, the right foot goes up 0.15 (its knee bends forward), the pelvis stays.
    model = placed(steps(0.0f, 0.15f));
    CHECK(math::approx_equal(model[hips].translation, Vec3{0, 1, 0}, 1e-4f));
    CHECK(math::approx_equal(model[left].translation, Vec3{0.1f, 0.1f, 0}, 1e-4f));
    CHECK(math::approx_equal(model[right].translation, Vec3{-0.1f, 0.25f, 0}, 1e-4f));
    CHECK(model[joint(skeleton, "right_knee")].translation.z > 0.0f);

    // A hole under the left foot: the pelvis drops so the left leg reaches it.
    model = placed(steps(-0.3f, 0.0f));
    CHECK(math::approx_equal(model[hips].translation, Vec3{0, 0.7f, 0}, 1e-4f));
    CHECK(math::approx_equal(model[left].translation, Vec3{0.1f, -0.2f, 0}, 1e-4f));
    CHECK(math::approx_equal(model[right].translation, Vec3{-0.1f, 0.1f, 0}, 1e-4f));

    // A slope: feet keep their height but turn with the ground.
    const Vec3 normal = math::normalize(Vec3{0.3f, 1, 0});
    model = placed(steps(0.0f, 0.0f, normal));
    CHECK(math::approx_equal(model[left].rotation * math::axis::y, normal, 1e-4f));

    // Smoothing: one 20 ms frame with a 20 ms halflife follows half of a sudden 0.2 rise.
    model = placed(steps(0.2f, 0.2f), 0.02f, 1);
    CHECK(model[hips].translation.y == doctest::Approx(1.1f).epsilon(1e-3));
    model = placed(steps(0.2f, 0.2f), 0.02f, 30);
    CHECK(model[hips].translation.y == doctest::Approx(1.2f).epsilon(1e-3));
}

TEST_CASE("Characters apply their goals after the animation") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Character character{skeleton};
    const anim::GoalId look = character.goals().add(*anim::look_at_goal(skeleton, "head"));
    character.goals().look_at(look).target = Vec3{-5, 1.65f, 0}; // 90 degrees to the right
    character.update(0.016f);
    const std::vector<math::Transform> model = model_of(skeleton, character.pose());
    CHECK(math::approx_equal(model[joint(skeleton, "head")].rotation * math::axis::z, -math::axis::x, 1e-4f));
    character.goals().set_enabled(look, false);
    character.update(0.016f);
    CHECK(math::approx_equal(model_of(skeleton, character.pose())[joint(skeleton, "head")].rotation * math::axis::z,
                             math::axis::z, 1e-4f));
}
