// pose.hpp: rest pose, stiffness, local access and local -> model.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/pose.hpp>

#include <doctest/doctest.h>

#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;

TEST_CASE("A new pose is the rest pose with default stiffness") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Pose pose{skeleton};
    REQUIRE(pose.joint_count() == skeleton.joint_count());
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(pose.local(i) == skeleton.rest_pose()[i]);
        CHECK(pose.stiffness()[i] == anim::k_default_stiffness);
    }
    CHECK(anim::Pose{}.joint_count() == 0);
}

TEST_CASE("set_local, the arrays and reset_to_rest") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Pose pose{skeleton};
    const math::Transform bent{.translation = {1, 2, 3}, .rotation = math::from_axis_angle(math::axis::x, 0.5f)};
    pose.set_local(3, bent);
    pose.stiffness()[3] = 0.25f;
    CHECK(pose.local(3) == bent);
    CHECK(pose.translations()[3] == bent.translation);
    CHECK(pose.rotations()[3] == bent.rotation);
    CHECK(pose.scales()[3] == math::Vec3{1, 1, 1});
    pose.scales()[3] = {2, 2, 2};
    CHECK(pose.local(3).scale == math::Vec3{2, 2, 2});

    pose.reset_to_rest(skeleton);
    CHECK(pose.local(3) == skeleton.rest_pose()[3]);
    CHECK(pose.stiffness()[3] == anim::k_default_stiffness);
}

TEST_CASE("to_model composes each joint with its parent's model transform") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Pose pose{skeleton};
    std::vector<math::Transform> model(skeleton.joint_count());
    anim::to_model(skeleton, pose, model);

    const auto joint = [&](const char* name) { return *skeleton.find_joint(name); };
    CHECK(math::approx_equal(model[joint("hips")].translation, math::Vec3{0, 1, 0}));
    CHECK(math::approx_equal(model[joint("head")].translation, math::Vec3{0, 1.65f, 0}));
    CHECK(math::approx_equal(model[joint("left_foot")].translation, math::Vec3{0.1f, 0.1f, 0}));
    // The arm's rest rotation turns its local +Y toward +X.
    CHECK(math::approx_equal(math::transform_vector(model[joint("left_arm")], math::axis::y), math::axis::x));

    // Bending the left knee moves the left foot only.
    pose.set_local(joint("left_knee"),
                   {.translation = {0, -0.45f, 0}, .rotation = math::from_axis_angle(math::axis::x, math::k_half_pi)});
    anim::to_model(skeleton, pose, model);
    CHECK(math::approx_equal(model[joint("left_foot")].translation, math::Vec3{0.1f, 0.55f, -0.45f}));
    CHECK(math::approx_equal(model[joint("right_foot")].translation, math::Vec3{-0.1f, 0.1f, 0}));
}

TEST_CASE("to_model and to_model_matrices agree, matrices also with non-uniform scale") {
    const math::Transform step{.translation = {0, 1, 0},
                               .rotation = math::from_axis_angle(math::normalize(math::Vec3{1, 2, 3}), 0.3f)};
    const anim::Skeleton skeleton = bytee::tests::chain(32, step);
    anim::Pose pose{skeleton};
    std::vector<math::Transform> model(skeleton.joint_count());
    std::vector<math::Mat4> matrices(skeleton.joint_count());
    anim::to_model(skeleton, pose, model);
    anim::to_model_matrices(skeleton, pose, matrices);
    for (std::size_t i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(math::approx_equal(math::to_mat4(model[i]), matrices[i], 1e-4f));
    }

    // Non-uniform scale: the matrices are the exact product of the local matrices.
    pose.scales()[0] = {1, 2, 3};
    anim::to_model_matrices(skeleton, pose, matrices);
    math::Mat4 expected = math::to_mat4(pose.local(0));
    CHECK(math::approx_equal(matrices[0], expected));
    for (anim::JointIndex i = 1; i < skeleton.joint_count(); ++i) {
        expected = expected * math::to_mat4(pose.local(i));
        CHECK(math::approx_equal(matrices[i], expected, 1e-4f));
    }
}
