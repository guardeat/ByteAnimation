// pose.hpp, property tests: blend_poses, add_pose_delta and local -> model on many random poses.

#include "support/print.hpp"
#include "support/random.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/pose.hpp>

#include <doctest/doctest.h>

#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::Random;

namespace {

constexpr int k_iterations = 500;
// A few float roundings of values up to ~10 (translations) or 1 (unit quaternions, weights).
constexpr float k_tolerance = 1e-5f;
// to_model vs to_model_matrices: chains of four joints with scales up to 2 amplify roundings of positions near 100.
constexpr float k_model_tolerance = 1e-3f;

// A random pose: translations within 10, any rotation, uniform scale in [0.5, 2), stiffness in [0, 1).
anim::Pose random_pose(const anim::Skeleton& skeleton, Random& random) {
    anim::Pose pose{skeleton};
    for (anim::JointIndex i = 0; i < pose.joint_count(); ++i) {
        pose.set_local(i, random.transform());
        pose.stiffness()[i] = random.uniform(0.0f, 1.0f);
    }
    return pose;
}

// Every joint of `a` and `b` agrees within `tolerance` (rotations up to sign: q and -q are the same rotation).
bool same_pose(const anim::Pose& a, const anim::Pose& b, float tolerance = k_tolerance) {
    for (anim::JointIndex i = 0; i < a.joint_count(); ++i) {
        if (!math::approx_equal(a.local(i), b.local(i), tolerance) ||
            !math::approx_equal(a.stiffness()[i], b.stiffness()[i], tolerance)) {
            return false;
        }
    }
    return true;
}

bool stiffness_in_unit_range(const anim::Pose& pose) {
    for (const float stiffness : pose.stiffness()) {
        if (!(stiffness >= 0.0f && stiffness <= 1.0f)) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE("Blending by 0 gives the first pose and by 1 the second") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{101u};
    anim::Pose out{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose a = random_pose(skeleton, random);
        const anim::Pose b = random_pose(skeleton, random);
        anim::blend_poses(a, b, 0.0f, {}, out);
        CHECK(same_pose(out, a));
        anim::blend_poses(a, b, 1.0f, {}, out);
        CHECK(same_pose(out, b));
    }
}

TEST_CASE("Blending a toward b by w equals blending b toward a by 1 - w") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{102u};
    anim::Pose forward{skeleton};
    anim::Pose backward{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose a = random_pose(skeleton, random);
        const anim::Pose b = random_pose(skeleton, random);
        const float weight = random.uniform(0.0f, 1.0f);
        anim::blend_poses(a, b, weight, {}, forward);
        anim::blend_poses(b, a, 1.0f - weight, {}, backward);
        CHECK(same_pose(forward, backward));
    }
}

TEST_CASE("A blend mask scales the weight per joint; a zero mask keeps the first pose") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{103u};
    const std::vector<float> zero_mask(skeleton.joint_count(), 0.0f);
    std::vector<float> mask(skeleton.joint_count());
    anim::Pose masked{skeleton};
    anim::Pose scaled{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose a = random_pose(skeleton, random);
        const anim::Pose b = random_pose(skeleton, random);
        const float weight = random.uniform(0.0f, 1.0f);
        anim::blend_poses(a, b, weight, zero_mask, masked);
        CHECK(same_pose(masked, a));

        for (float& value : mask) {
            value = random.uniform(0.0f, 1.0f);
        }
        anim::blend_poses(a, b, weight, mask, masked);
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            anim::blend_poses(a, b, weight * mask[joint], {}, scaled);
            CHECK(masked.local(joint) == scaled.local(joint));
            CHECK(masked.stiffness()[joint] == scaled.stiffness()[joint]);
        }
    }
}

TEST_CASE("Blending into one of its inputs gives the same pose as blending into another") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{104u};
    anim::Pose expected{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Pose a = random_pose(skeleton, random);
        anim::Pose b = random_pose(skeleton, random);
        const float weight = random.uniform(0.0f, 1.0f);
        anim::blend_poses(a, b, weight, {}, expected);
        anim::Pose into_b = b;
        anim::blend_poses(a, into_b, weight, {}, into_b);
        CHECK(same_pose(into_b, expected, 0.0f));
        anim::blend_poses(a, b, weight, {}, a);
        CHECK(same_pose(a, expected, 0.0f));
    }
}

TEST_CASE("Blended stiffness stays in [0, 1]") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{105u};
    anim::Pose out{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        anim::Pose a = random_pose(skeleton, random);
        anim::Pose b = random_pose(skeleton, random);
        // The ends of the range too, where rounding could step outside it.
        a.stiffness()[0] = 0.0f;
        b.stiffness()[0] = 1.0f;
        a.stiffness()[1] = 1.0f;
        b.stiffness()[1] = 0.0f;
        anim::blend_poses(a, b, random.uniform(0.0f, 1.0f), {}, out);
        CHECK(stiffness_in_unit_range(out));
        anim::blend_poses(a, b, 1.0f, {}, out);
        CHECK(stiffness_in_unit_range(out));
    }
}

TEST_CASE("Adding the difference between a pose and itself, or adding with weight 0, keeps the base") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{106u};
    anim::Pose out{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose base = random_pose(skeleton, random);
        const anim::Pose reference = random_pose(skeleton, random);
        const anim::Pose layer = random_pose(skeleton, random);
        anim::add_pose_delta(base, reference, reference, random.uniform(0.0f, 1.0f), {}, out);
        CHECK(same_pose(out, base));
        anim::add_pose_delta(base, layer, reference, 0.0f, {}, out);
        CHECK(same_pose(out, base));
        anim::Pose in_place = base;
        anim::add_pose_delta(in_place, reference, reference, 1.0f, {}, in_place);
        CHECK(same_pose(in_place, base));
    }
}

TEST_CASE("Added stiffness is clamped to [0, 1]") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{107u};
    anim::Pose out{skeleton};
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose base = random_pose(skeleton, random);
        const anim::Pose layer = random_pose(skeleton, random);
        const anim::Pose reference = random_pose(skeleton, random);
        // Weights past 1 push stiffness far outside the range before the clamp.
        anim::add_pose_delta(base, layer, reference, random.uniform(0.0f, 3.0f), {}, out);
        CHECK(stiffness_in_unit_range(out));
    }
}

TEST_CASE("to_model and to_model_matrices agree for uniform scale") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{108u};
    std::vector<math::Transform> model(skeleton.joint_count());
    std::vector<math::Mat4> matrices(skeleton.joint_count());
    for (int i = 0; i < k_iterations; ++i) {
        const anim::Pose pose = random_pose(skeleton, random);
        anim::to_model(skeleton, pose, model);
        anim::to_model_matrices(skeleton, pose, matrices);
        for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
            const math::Mat4 expected = math::to_mat4(model[joint]);
            for (std::size_t column = 0; column < 4; ++column) {
                CHECK(math::approx_equal(matrices[joint].columns[column], expected.columns[column], k_model_tolerance));
            }
        }
    }
}
