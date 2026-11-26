// clip.hpp: building, validation, sampling (interpolation, rest values, stiffness) and time wrapping.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/clip.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <limits>
#include <span>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

anim::Error build_error(const anim::ClipBuilder& builder) {
    const anim::Result<anim::Clip> clip = builder.build();
    REQUIRE_FALSE(clip.has_value());
    return clip.error();
}

anim::Clip build(const anim::ClipBuilder& builder) {
    anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    return *std::move(clip);
}

} // namespace

TEST_CASE("Joints and channels without keys hold the rest pose and default stiffness") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton, "nod"};
    builder.rotation("head", {{0.0f, Quat{}}, {1.0f, math::from_axis_angle(math::axis::x, 0.5f)}});
    const anim::Clip clip = build(builder);
    CHECK(clip.name() == "nod");
    CHECK(clip.duration() == 1.0f);
    CHECK(clip.joint_count() == skeleton.joint_count());

    anim::Pose pose{skeleton};
    pose.stiffness()[0] = 0.0f; // overwritten by sampling
    clip.sample(0.5f, pose);
    const anim::JointIndex head = *skeleton.find_joint("head");
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(pose.stiffness()[i] == anim::k_default_stiffness);
        CHECK(pose.translations()[i] == skeleton.rest_pose()[i].translation);
        CHECK(pose.scales()[i] == skeleton.rest_pose()[i].scale);
        if (i != head) {
            CHECK(pose.rotations()[i] == skeleton.rest_pose()[i].rotation);
        }
    }
    CHECK(math::approx_same_rotation(pose.rotations()[head], math::from_axis_angle(math::axis::x, 0.25f), 1e-3f));
}

TEST_CASE("Linear and step interpolation between keys, holding the ends") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton};
    builder.translation("hips", {{0.5f, Vec3{0, 1, 0}}, {1.5f, Vec3{2, 1, 0}}, {2.0f, Vec3{2, 3, 0}}})
        .scale("spine", {{0.0f, Vec3{1, 1, 1}}, {1.0f, Vec3{3, 3, 3}}}, anim::Interpolation::Step)
        .stiffness("left_arm", {{0.0f, 1.0f}, {2.0f, 0.0f}});
    const anim::Clip clip = build(builder);
    REQUIRE(clip.duration() == 2.0f);
    const anim::JointIndex hips = *skeleton.find_joint("hips");
    const anim::JointIndex spine = *skeleton.find_joint("spine");
    const anim::JointIndex arm = *skeleton.find_joint("left_arm");
    anim::Pose pose{skeleton};

    const auto hips_at = [&](float time) {
        clip.sample(time, pose, anim::Wrap::Clamp);
        return pose.translations()[hips];
    };
    CHECK(hips_at(0.0f) == Vec3{0, 1, 0}); // before the first key: its value
    CHECK(hips_at(0.5f) == Vec3{0, 1, 0});
    CHECK(math::approx_equal(hips_at(1.0f), Vec3{1, 1, 0}));
    CHECK(hips_at(1.5f) == Vec3{2, 1, 0}); // exactly on a key
    CHECK(math::approx_equal(hips_at(1.75f), Vec3{2, 2, 0}));
    CHECK(hips_at(2.0f) == Vec3{2, 3, 0});

    clip.sample(0.99f, pose, anim::Wrap::Clamp);
    CHECK(pose.scales()[spine] == Vec3{1, 1, 1}); // step: the previous key until the next
    CHECK(pose.stiffness()[arm] == doctest::Approx(0.505f));
    clip.sample(1.0f, pose, anim::Wrap::Clamp);
    CHECK(pose.scales()[spine] == Vec3{3, 3, 3});
    clip.sample(1.9f, pose, anim::Wrap::Clamp);
    CHECK(pose.scales()[spine] == Vec3{3, 3, 3}); // after the last key: hold
    CHECK(pose.stiffness()[arm] == doctest::Approx(0.05f));
}

TEST_CASE("sample_joint is what sample writes for that joint; is_for names the skeleton") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton, "mixed"};
    builder.translation("hips", {{0.5f, Vec3{0, 1, 0}}, {1.5f, Vec3{2, 1, 0}}})
        .rotation("spine", {{0.0f, Quat{}}, {2.0f, math::from_axis_angle(math::axis::y, 1.0f)}})
        .scale("head", {{0.0f, Vec3{1, 1, 1}}, {1.0f, Vec3{3, 3, 3}}}, anim::Interpolation::Step);
    const anim::Clip clip = build(builder);
    anim::Pose pose{skeleton};
    for (const anim::Wrap wrap : {anim::Wrap::Loop, anim::Wrap::Clamp}) {
        for (float time = -0.75f; time < 3.0f; time += 0.25f) {
            clip.sample(time, pose, wrap);
            for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
                CHECK(clip.sample_joint(i, time, wrap) == pose.local(i)); // the same code path: bit for bit
            }
        }
    }

    CHECK(clip.is_for(skeleton));
    CHECK(clip.is_for(bytee::tests::humanoid()));                              // an identical skeleton built again
    CHECK_FALSE(clip.is_for(bytee::tests::chain(skeleton.joint_count(), {}))); // same size, other hierarchy
    CHECK_FALSE(anim::Clip{}.is_for(skeleton));
}

TEST_CASE("Rotations are normalized and interpolate along the shortest path") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton};
    // The second key is on the other hemisphere and not unit length.
    builder.rotation("spine", {{0.0f, math::from_axis_angle(math::axis::y, 0.2f)},
                               {1.0f, -math::from_axis_angle(math::axis::y, 0.6f) * 3.0f}});
    const anim::Clip clip = build(builder);
    anim::Pose pose{skeleton};
    clip.sample(1.0f, pose, anim::Wrap::Clamp);
    const anim::JointIndex spine = *skeleton.find_joint("spine");
    CHECK(math::length(pose.rotations()[spine]) == doctest::Approx(1.0f));
    clip.sample(0.5f, pose, anim::Wrap::Clamp);
    CHECK(math::approx_same_rotation(pose.rotations()[spine], math::from_axis_angle(math::axis::y, 0.4f), 1e-4f));
}

TEST_CASE("wrap_time loops or clamps") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton};
    builder.duration(2.0f).translation("hips", {{0.0f, Vec3{}}, {1.0f, Vec3{1, 0, 0}}});
    const anim::Clip clip = build(builder);
    CHECK(clip.duration() == 2.0f); // explicit: longer than the last key
    CHECK(clip.wrap_time(0.5f, anim::Wrap::Loop) == 0.5f);
    CHECK(clip.wrap_time(2.0f, anim::Wrap::Loop) == 0.0f);
    CHECK(clip.wrap_time(4.5f, anim::Wrap::Loop) == doctest::Approx(0.5f));
    CHECK(clip.wrap_time(-0.5f, anim::Wrap::Loop) == doctest::Approx(1.5f));
    CHECK(clip.wrap_time(-1e-9f, anim::Wrap::Loop) < 2.0f);
    CHECK(clip.wrap_time(5.0f, anim::Wrap::Clamp) == 2.0f);
    CHECK(clip.wrap_time(-5.0f, anim::Wrap::Clamp) == 0.0f);

    anim::Pose pose{skeleton};
    clip.sample(2.5f, pose); // loops to 0.5
    CHECK(math::approx_equal(pose.translations()[0], Vec3{0.5f, 0, 0}));
    clip.sample(1.5f, pose); // between the last key and the duration: hold
    CHECK(pose.translations()[0] == Vec3{1, 0, 0});

    // A clip without keys has duration 0 and samples the rest pose at any time.
    const anim::Clip still = build(anim::ClipBuilder{skeleton});
    CHECK(still.duration() == 0.0f);
    CHECK(still.wrap_time(3.0f, anim::Wrap::Loop) == 0.0f);
    still.sample(3.0f, pose);
    CHECK(pose.translations()[0] == skeleton.rest_pose()[0].translation);
}

TEST_CASE("build() rejects invalid tracks with a clear message") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto error_of = [&](auto&& configure) {
        anim::ClipBuilder builder{skeleton, "bad"};
        configure(builder);
        return build_error(builder);
    };

    anim::Error error = error_of([](anim::ClipBuilder& b) { b.rotation("tail", {{0.0f, Quat{}}}); });
    CHECK(error.code == anim::ErrorCode::InvalidData);
    CHECK(error.message == "rotation track for unknown joint 'tail'");

    error = error_of(
        [](anim::ClipBuilder& b) { b.translation("hips", {{0.0f, Vec3{}}}).translation("hips", {{1.0f, Vec3{}}}); });
    CHECK(error.message == "two translation tracks for joint 'hips'");

    error = error_of([](anim::ClipBuilder& b) { b.scale("hips", std::span<const anim::ScaleKey>{}); });
    CHECK(error.message == "scale track of joint 'hips' has no keys");

    error = error_of([](anim::ClipBuilder& b) { b.translation("hips", {{1.0f, Vec3{}}, {1.0f, Vec3{}}}); });
    CHECK(error.message == "translation keys of joint 'hips' are not in increasing time order");

    error = error_of([](anim::ClipBuilder& b) { b.translation("hips", {{-1.0f, Vec3{}}}); });
    CHECK(error.message == "translation key 0 of joint 'hips' has an invalid time -1");

    error = error_of([&](anim::ClipBuilder& b) { b.translation("hips", {{0.0f, Vec3{nan, 0, 0}}}); });
    CHECK(error.message == "translation key 0 of joint 'hips' is not finite");

    error = error_of([](anim::ClipBuilder& b) { b.rotation("head", {{0.0f, Quat{0, 0, 0, 0}}}); });
    CHECK(error.message == "rotation key 0 of joint 'head' is a zero quaternion");

    error = error_of([](anim::ClipBuilder& b) { b.stiffness("head", {{0.0f, 1.5f}}); });
    CHECK(error.message == "stiffness key 0 of joint 'head' is 1.5, outside [0, 1]");

    error = error_of([](anim::ClipBuilder& b) { b.duration(1.0f).stiffness("head", {{2.0f, 0.5f}}); });
    CHECK(error.message == "stiffness key 0 of joint 'head' at 2s is after the duration 1s");

    error = error_of([](anim::ClipBuilder& b) { b.duration(-1.0f); });
    CHECK(error.code == anim::ErrorCode::InvalidArgument);
    CHECK(error.message == "clip 'bad' has an invalid duration -1");
}

TEST_CASE("key_count includes one key per rest-value channel") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton};
    builder.rotation("head", {{0.0f, Quat{}}, {0.5f, Quat{}}, {1.0f, Quat{}}});
    const anim::Clip clip = build(builder);
    CHECK(clip.key_count() == 4 * skeleton.joint_count() + 2);
}

TEST_CASE("Long tracks find the right keys at any time") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    // Keys at k / 30 s with value k: linear sampling returns time * 30 (held after the last key).
    for (const std::size_t key_count : {2u, 3u, 7u, 8u, 61u, 64u, 100u}) {
        std::vector<anim::StiffnessKey> keys;
        std::vector<anim::TranslationKey> translations;
        for (std::size_t k = 0; k < key_count; ++k) {
            const float time = static_cast<float>(k) / 30.0f;
            keys.push_back({time, static_cast<float>(k) / static_cast<float>(key_count)});
            translations.push_back({time, Vec3{static_cast<float>(k), 0, 0}});
        }
        anim::ClipBuilder builder{skeleton};
        builder.duration(static_cast<float>(key_count) / 30.0f)
            .translation("hips", translations)
            .stiffness("head", keys, anim::Interpolation::Step);
        const anim::Clip clip = build(builder);
        const anim::JointIndex hips = *skeleton.find_joint("hips");
        const anim::JointIndex head = *skeleton.find_joint("head");
        anim::Pose pose{skeleton};
        for (float time = 0.0f; time < clip.duration(); time += 0.0071f) {
            clip.sample(time, pose, anim::Wrap::Clamp);
            const float last = static_cast<float>(key_count - 1);
            CHECK(pose.translations()[hips].x == doctest::Approx(std::min(time * 30.0f, last)).epsilon(1e-4));
            const std::size_t previous = std::min(static_cast<std::size_t>(time * 30.0f), key_count - 1);
            const float expected = keys[previous].time <= time ? keys[previous].value : keys[previous - 1].value;
            CHECK(pose.stiffness()[head] == expected);
        }
    }
}

TEST_CASE("Tracks accept braced lists, vectors, arrays and spans") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::vector<anim::ScaleKey> scales{{0.0f, Vec3{1, 1, 1}}, {1.0f, Vec3{2, 2, 2}}};
    const std::array<anim::StiffnessKey, 2> stiffness{{{0.0f, 1.0f}, {1.0f, 0.5f}}};
    anim::ClipBuilder builder{skeleton};
    builder.translation("hips", {{0.0f, Vec3{}}, {1.0f, Vec3{1, 0, 0}}})
        .scale("spine", scales)
        .stiffness("head", stiffness)
        .rotation("head", std::span<const anim::RotationKey>{});
    CHECK(build_error(builder).message == "rotation track of joint 'head' has no keys");
}

TEST_CASE("Events from the builder are validated and sorted") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::ClipBuilder builder{skeleton, "steps"};
    builder.duration(1.0f).event("right", 0.75f).event("left", 0.25f);
    const anim::Clip clip = build(builder);
    REQUIRE(clip.events().size() == 2);
    CHECK(clip.events()[0] == anim::ClipEvent{"left", 0.25f});
    CHECK(clip.events()[1] == anim::ClipEvent{"right", 0.75f});

    builder.event("late", 2.0f);
    CHECK(build_error(builder).message == "event 'late' at 2s is outside [0, 1]");
    CHECK(build_error(anim::ClipBuilder{skeleton, "steps"}.event("", 0.0f)).message ==
          "clip 'steps' has an event without a name");
}
