// ik.hpp: two-bone IK, look-at, rest axes and model-space translation.

#include "support/print.hpp"
#include "support/random.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/ik.hpp>

#include <doctest/doctest.h>

#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

anim::JointIndex joint(const anim::Skeleton& skeleton, const char* name) {
    return *skeleton.find_joint(name);
}

// The model transforms of `pose`, computed from scratch (to check that solvers keep `model` consistent).
std::vector<math::Transform> fresh_model(const anim::Skeleton& skeleton, const anim::Pose& pose) {
    std::vector<math::Transform> model(skeleton.joint_count());
    anim::to_model(skeleton, pose, model);
    return model;
}

// A humanoid with its left knee slightly bent forward (+Z), so the leg has a natural bend side.
anim::Pose bent_pose(const anim::Skeleton& skeleton) {
    anim::Pose pose{skeleton};
    pose.rotations()[joint(skeleton, "left_leg")] = math::from_axis_angle(math::axis::x, -0.2f);
    pose.rotations()[joint(skeleton, "left_knee")] = math::from_axis_angle(math::axis::x, 0.4f);
    return pose;
}

} // namespace

TEST_CASE("find_two_bone_chain walks up two parents") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Result<anim::TwoBoneChain> leg = anim::find_two_bone_chain(skeleton, "left_foot");
    REQUIRE(leg.has_value());
    CHECK(leg->root == joint(skeleton, "left_leg"));
    CHECK(leg->mid == joint(skeleton, "left_knee"));
    CHECK(leg->end == joint(skeleton, "left_foot"));
    CHECK(anim::find_two_bone_chain(skeleton, "tail").error().message == "two-bone chain: unknown joint 'tail'");
    CHECK(anim::find_two_bone_chain(skeleton, "spine").error().message ==
          "two-bone chain: joint 'spine' has fewer than two ancestors");
}

TEST_CASE("Two-bone IK puts the end on reachable targets, keeps bone lengths and the end's rotation") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::TwoBoneChain leg = *anim::find_two_bone_chain(skeleton, "left_foot");
    bytee::tests::Random random;
    for (int i = 0; i < 300; ++i) {
        anim::Pose pose = bent_pose(skeleton);
        std::vector<math::Transform> model = fresh_model(skeleton, pose);
        const Vec3 hip = model[leg.root].translation;
        const math::Quat foot_rotation = model[leg.end].rotation;
        // A target within reach: between 0.1 and 0.85 (the leg is 0.9 long) from the hip, below it.
        Vec3 direction = random.unit_vec3();
        direction.y = -math::abs(direction.y) - 0.3f;
        const Vec3 target = hip + math::normalize(direction) * random.uniform(0.1f, 0.85f);

        anim::solve_two_bone(skeleton, pose, model, leg, {.target = target});
        const std::vector<math::Transform> check = fresh_model(skeleton, pose);
        CHECK(math::approx_equal(check[leg.end].translation, target, 1e-4f));
        CHECK(math::approx_equal(model[leg.end].translation, check[leg.end].translation, 1e-5f)); // model kept up
        CHECK(
            math::approx_equal(model[joint(skeleton, "head")].translation, check[joint(skeleton, "head")].translation));
        CHECK(math::distance(check[leg.root].translation, check[leg.mid].translation) == doctest::Approx(0.45f));
        CHECK(math::distance(check[leg.mid].translation, check[leg.end].translation) == doctest::Approx(0.45f));
        CHECK(math::approx_same_rotation(check[leg.end].rotation, foot_rotation, 1e-4f));
    }
}

TEST_CASE("Two-bone IK: out of reach stretches toward the target; the pole picks the bend side; weight blends") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::TwoBoneChain leg = *anim::find_two_bone_chain(skeleton, "left_foot");
    anim::Pose pose = bent_pose(skeleton);
    std::vector<math::Transform> model = fresh_model(skeleton, pose);
    const Vec3 hip = model[leg.root].translation;

    // Too far: the leg points straight at the target, at full length.
    const Vec3 far = hip + Vec3{0.0f, -3.0f, 1.0f};
    anim::solve_two_bone(skeleton, pose, model, leg, {.target = far});
    CHECK(math::distance(model[leg.end].translation, hip) == doctest::Approx(0.9f).epsilon(1e-3));
    CHECK(math::approx_equal(math::normalize(model[leg.end].translation - hip), math::normalize(far - hip), 1e-3f));

    // The knee goes to the pole's side.
    for (const Vec3 pole : {Vec3{0, 0, 1}, Vec3{0, 0, -1}, Vec3{1, 0, 0}}) {
        pose = bent_pose(skeleton);
        model = fresh_model(skeleton, pose);
        const Vec3 target = hip + Vec3{0.0f, -0.6f, 0.0f};
        anim::solve_two_bone(skeleton, pose, model, leg, {.target = target, .pole = pole});
        const Vec3 knee_offset = model[leg.mid].translation - hip;
        CHECK(math::dot(knee_offset, pole) > 0.1f);
        CHECK(math::approx_equal(model[leg.end].translation, target, 1e-4f));
    }

    // Weight 0 leaves the pose alone; weight 0.5 goes halfway.
    pose = bent_pose(skeleton);
    model = fresh_model(skeleton, pose);
    const Vec3 start = model[leg.end].translation;
    const Vec3 target = hip + Vec3{0.2f, -0.5f, 0.2f};
    anim::solve_two_bone(skeleton, pose, model, leg, {.target = target, .weight = 0.0f});
    CHECK(model[leg.end].translation == start);
    anim::solve_two_bone(skeleton, pose, model, leg, {.target = target, .weight = 0.5f});
    CHECK(math::approx_equal(model[leg.end].translation, math::lerp(start, target, 0.5f), 1e-4f));

    // A straight chain with no pole still bends somewhere and reaches the target.
    anim::Pose straight{skeleton};
    model = fresh_model(skeleton, straight);
    anim::solve_two_bone(skeleton, straight, model, leg, {.target = hip + Vec3{0.0f, -0.5f, 0.0f}});
    CHECK(math::approx_equal(model[leg.end].translation, hip + Vec3{0.0f, -0.5f, 0.0f}, 1e-4f));
}

TEST_CASE("Look-at turns a joint's axis to the target, within its limit and weight") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::JointIndex head = joint(skeleton, "head");
    const auto forward_after = [&](const anim::LookAtTarget& target) {
        anim::Pose pose{skeleton};
        std::vector<math::Transform> model = fresh_model(skeleton, pose);
        anim::solve_look_at(skeleton, pose, model, head, target);
        const std::vector<math::Transform> check = fresh_model(skeleton, pose);
        CHECK(math::approx_same_rotation(model[head].rotation, check[head].rotation));
        return check[head].rotation * target.forward;
    };
    const Vec3 head_position = fresh_model(skeleton, anim::Pose{skeleton})[head].translation;
    const Vec3 left = head_position + Vec3{2, 0, 0};
    CHECK(math::approx_equal(forward_after({.target = left}), math::axis::x, 1e-5f));
    // Limited to 30 degrees from the animated +Z.
    const Vec3 limited = forward_after({.target = left, .max_angle = math::radians(30.0f)});
    CHECK(math::angle_between(limited, math::axis::z) == doctest::Approx(math::radians(30.0f)).epsilon(1e-3));
    // Half weight: halfway.
    const Vec3 half = forward_after({.target = left, .weight = 0.5f});
    CHECK(math::angle_between(half, math::axis::z) == doctest::Approx(math::radians(45.0f)).epsilon(1e-3));
    // Nothing to do at weight 0 or at the joint itself.
    CHECK(math::approx_equal(forward_after({.target = left, .weight = 0.0f}), math::axis::z));
    CHECK(math::approx_equal(forward_after({.target = head_position}), math::axis::z));
}

TEST_CASE("rest_local_axis and translate_in_model") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    // The left arm's rest rotation turns its local +Y to model +X.
    CHECK(math::approx_equal(anim::rest_local_axis(skeleton, joint(skeleton, "left_arm"), math::axis::x), math::axis::y,
                             1e-5f));
    CHECK(math::approx_equal(anim::rest_local_axis(skeleton, joint(skeleton, "head"), math::axis::z), math::axis::z));

    anim::Pose pose{skeleton};
    pose.rotations()[joint(skeleton, "hips")] = math::from_axis_angle(math::axis::y, 1.0f);
    std::vector<math::Transform> model = fresh_model(skeleton, pose);
    const std::vector<math::Transform> before = model;
    anim::translate_in_model(skeleton, pose, model, joint(skeleton, "spine"), Vec3{0, -0.1f, 0.3f});
    const std::vector<math::Transform> check = fresh_model(skeleton, pose);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        const bool moved = skeleton.is_ancestor(joint(skeleton, "spine"), i);
        CHECK(math::approx_equal(check[i].translation, before[i].translation + (moved ? Vec3{0, -0.1f, 0.3f} : Vec3{}),
                                 1e-5f));
        CHECK(math::approx_equal(model[i].translation, check[i].translation, 1e-5f));
    }
}
