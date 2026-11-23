// motion.hpp / program.hpp: building motions, compiling them, and evaluating programs (clips, blends, masks,
// additive layers, parameters, clip times, shared programs).

#include "support/print.hpp"
#include "support/random.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <array>
#include <span>
#include <type_traits>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

// Two-key clips over 1 s on the humanoid: "hips" moves from x = 0 to x = `distance`, "spine" turns about Y to
// `angle`, "head" stiffness goes from 1 to `stiffness`.
anim::Clip moving_clip(const anim::Skeleton& skeleton, const char* name, float distance, float angle, float stiffness) {
    anim::ClipBuilder builder{skeleton, name};
    builder.translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{distance, 1, 0}}})
        .rotation("spine", {{0.0f, Quat{}}, {1.0f, math::from_axis_angle(math::axis::y, angle)}})
        .stiffness("head", {{0.0f, 1.0f}, {1.0f, stiffness}});
    return *builder.build();
}

anim::JointIndex joint(const anim::Skeleton& skeleton, const char* name) {
    return *skeleton.find_joint(name);
}

anim::Program compile(const anim::MotionBuilder& builder, anim::Motion output) {
    anim::Result<anim::Program> program = builder.compile(output);
    if (!program) {
        FAIL(program.error().message);
    }
    return *std::move(program);
}

} // namespace

TEST_CASE("A clip motion plays its clip as time advances") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 1.0f, 0.5f);
    anim::MotionBuilder m{skeleton};
    const anim::Program program = compile(m, m.clip(walk));
    CHECK(program.clip_count() == 1);
    CHECK(program.stack_depth() == 1);

    anim::ProgramState state{program};
    anim::Pose pose{skeleton};
    anim::Pose expected{skeleton};
    for (int frame = 0; frame < 30; ++frame) {
        state.update(0.07f);
        state.evaluate(pose);
        walk.sample(0.07f * static_cast<float>(frame + 1), expected);
        for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
            CHECK(math::approx_equal(pose.local(i), expected.local(i), 1e-4f));
            CHECK(pose.stiffness()[i] == doctest::Approx(expected.stiffness()[i]));
        }
    }
}

TEST_CASE("Clip options: speed, start time, clamping; reset restarts") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 1.0f, 0.5f);
    anim::MotionBuilder m{skeleton};
    const anim::Program program =
        compile(m, m.clip(walk, {.speed = 2.0f, .wrap = anim::Wrap::Clamp, .start_time = 0.25f}));
    anim::ProgramState state{program};
    CHECK(state.clip_time(0) == 0.25f);
    state.update(0.25f);
    CHECK(state.clip_time(0) == doctest::Approx(0.75f));
    state.update(1.0f);
    CHECK(state.clip_time(0) == 1.0f); // clamped at the end
    state.reset();
    CHECK(state.clip_time(0) == 0.25f);
    state.set_clip_time(0, 0.5f);
    anim::Pose pose{skeleton};
    state.evaluate(pose);
    CHECK(math::approx_equal(pose.translations()[joint(skeleton, "hips")], Vec3{1, 1, 0}));
}

TEST_CASE("blend interpolates every channel, stiffness included, by a constant or a parameter") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 0.25f);
    const anim::Program program = compile(m, blend(m.clip(walk), m.clip(run), speed));
    CHECK(program.param_count() == 1);
    CHECK(program.param_name(0) == "speed");
    CHECK(program.stack_depth() == 2);

    anim::ProgramState state{program};
    state.update(1.0f - 1e-6f); // at the end of both clips (looping: just before wrapping)
    anim::Pose pose{skeleton};
    const auto check_blend = [&](float w) {
        state.evaluate(pose);
        CHECK(pose.translations()[joint(skeleton, "hips")].x ==
              doctest::Approx(math::lerp(2.0f, 4.0f, w)).epsilon(1e-4));
        CHECK(math::approx_same_rotation(pose.rotations()[joint(skeleton, "spine")],
                                         math::from_axis_angle(math::axis::y, math::lerp(0.4f, 1.2f, w)), 2e-3f));
        CHECK(pose.stiffness()[joint(skeleton, "head")] == doctest::Approx(1.0f - w).epsilon(1e-4));
    };
    check_blend(0.25f); // the initial value
    state.set(speed, 0.0f);
    check_blend(0.0f);
    CHECK(state.set("speed", 1.0f));
    check_blend(1.0f);
    state.set(speed, 7.0f); // parameters are clamped to [0, 1] as weights
    check_blend(1.0f);
    CHECK(state.get(speed) == 7.0f);
    CHECK_FALSE(state.set("direction", 1.0f));
}

TEST_CASE("A subtree mask limits a blend to part of the skeleton") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip wave = moving_clip(skeleton, "wave", 5.0f, 1.2f, 0.2f);
    anim::MotionBuilder m{skeleton};
    const anim::Mask upper = m.subtree_mask("spine");
    const anim::Program program = compile(m, blend(m.clip(walk), m.clip(wave), 1.0f, upper));
    anim::ProgramState state{program};
    state.update(0.999f);
    anim::Pose pose{skeleton};
    anim::Pose walk_pose{skeleton};
    anim::Pose wave_pose{skeleton};
    state.evaluate(pose);
    walk.sample(0.999f, walk_pose);
    wave.sample(0.999f, wave_pose);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        const bool in_upper_body = skeleton.is_ancestor(joint(skeleton, "spine"), i);
        const anim::Pose& expected = in_upper_body ? wave_pose : walk_pose;
        CAPTURE(skeleton.name(i));
        CHECK(math::approx_equal(pose.local(i), expected.local(i), 1e-5f));
        CHECK(pose.stiffness()[i] == doctest::Approx(expected.stiffness()[i]));
    }
}

TEST_CASE("additive adds a clip's difference to the rest pose (or to a reference) onto the base") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    // The lean clip turns the spine by 0.3 about X and drops head stiffness to 0.6, at every time.
    anim::ClipBuilder lean_builder{skeleton, "lean"};
    lean_builder.rotation("spine", {{0.0f, math::from_axis_angle(math::axis::x, 0.3f)}})
        .stiffness("head", {{0.0f, 0.6f}});
    const anim::Clip lean = *lean_builder.build();

    anim::MotionBuilder m{skeleton};
    const anim::Param amount = m.param("lean", 1.0f);
    const anim::Program program = compile(m, additive(m.clip(walk), m.clip(lean), amount));
    anim::ProgramState state{program};
    state.update(0.5f);
    anim::Pose pose{skeleton};
    anim::Pose walk_pose{skeleton};
    walk.sample(0.5f, walk_pose);
    const anim::JointIndex spine = joint(skeleton, "spine");
    const anim::JointIndex head = joint(skeleton, "head");

    state.evaluate(pose);
    CHECK(math::approx_same_rotation(pose.rotations()[spine],
                                     walk_pose.rotations()[spine] * math::from_axis_angle(math::axis::x, 0.3f), 1e-5f));
    CHECK(pose.stiffness()[head] == doctest::Approx(0.6f)); // 1 + (0.6 - 1)
    CHECK(math::approx_equal(pose.local(joint(skeleton, "left_foot")), walk_pose.local(joint(skeleton, "left_foot"))));

    state.set(amount, 0.5f);
    state.evaluate(pose);
    CHECK(math::approx_same_rotation(
        pose.rotations()[spine], walk_pose.rotations()[spine] * math::from_axis_angle(math::axis::x, 0.15f), 1e-3f));
    CHECK(pose.stiffness()[head] == doctest::Approx(0.8f));

    state.set(amount, 0.0f);
    state.evaluate(pose);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(math::approx_equal(pose.local(i), walk_pose.local(i), 1e-5f));
    }

    // Relative to the clip itself: no difference at all.
    anim::MotionBuilder m2{skeleton};
    const anim::Motion lean_motion = m2.clip(lean);
    const anim::Program self = compile(m2, m2.additive(m2.clip(walk), lean_motion, lean_motion));
    anim::ProgramState self_state{self};
    self_state.update(0.5f);
    self_state.evaluate(pose);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(math::approx_equal(pose.local(i), walk_pose.local(i), 1e-5f));
    }
}

TEST_CASE("One program, many independent states") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed");
    const anim::Program program = compile(m, blend(m.clip(walk), m.clip(run), speed));
    anim::ProgramState slow{program};
    anim::ProgramState fast{program};
    fast.set(speed, 1.0f);
    slow.update(0.5f);
    fast.update(0.25f);
    anim::Pose slow_pose{skeleton};
    anim::Pose fast_pose{skeleton};
    slow.evaluate(slow_pose);
    fast.evaluate(fast_pose);
    const anim::JointIndex hips = joint(skeleton, "hips");
    CHECK(slow_pose.translations()[hips].x == doctest::Approx(1.0f)); // walk at 0.5 s
    CHECK(fast_pose.translations()[hips].x == doctest::Approx(1.0f)); // run at 0.25 s
}

TEST_CASE("Deeply nested motions compile and evaluate") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    anim::MotionBuilder m{skeleton};
    anim::Motion motion = m.clip(walk);
    for (int i = 0; i < 2000; ++i) { // a right-leaning chain: the stack stays at depth 2
        motion = blend(motion, m.rest(), 0.0f);
    }
    anim::Motion left = m.rest();
    for (int i = 0; i < 50; ++i) { // a left-leaning chain: every level keeps one pose on the stack
        left = blend(m.rest(), left, 1.0f);
    }
    const anim::Program program = compile(m, blend(motion, left, 0.0f));
    CHECK(program.stack_depth() == 52);
    anim::ProgramState state{program};
    state.update(0.5f);
    anim::Pose pose{skeleton};
    state.evaluate(pose);
    CHECK(pose.translations()[joint(skeleton, "hips")].x == doctest::Approx(1.0f));
}

TEST_CASE("compile() reports the first mistake") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Skeleton other = bytee::tests::chain(4, {});
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    anim::ClipBuilder foreign_builder{other, "foreign"};
    const anim::Clip foreign = *foreign_builder.build();
    const auto error_of = [&](auto&& build) {
        anim::MotionBuilder m{skeleton};
        const anim::Result<anim::Program> program = m.compile(build(m));
        REQUIRE_FALSE(program.has_value());
        CHECK(program.error().code == anim::ErrorCode::InvalidArgument);
        return program.error().message;
    };
    CHECK(error_of([&](anim::MotionBuilder& m) { return m.clip(foreign); }) ==
          "clip 'foreign' was built for another skeleton");
    CHECK(error_of([&](anim::MotionBuilder& m) {
              return blend(m.clip(walk), m.rest(), 1.0f, m.subtree_mask("tail"));
          }) == "mask for unknown joint 'tail'");
    CHECK(error_of([&](anim::MotionBuilder& m) {
              static_cast<void>(m.param("speed"));
              return blend(m.clip(walk), m.rest(), m.param("speed"));
          }) == "duplicate parameter 'speed'");
    CHECK(error_of([&](anim::MotionBuilder& m) { return blend(m.clip(walk), m.rest(), 1.5f); }) ==
          "blend weight 1.5 is outside [0, 1]");
    CHECK(error_of([&](anim::MotionBuilder& m) {
              const std::vector<float> weights(3, 1.0f);
              return additive(m.clip(walk), m.rest(), 1.0f, m.mask(weights));
          }) == "mask has 3 weights, the skeleton 11 joints");
    CHECK(error_of([&](anim::MotionBuilder&) { return anim::Motion{}; }) ==
          "compile: the motion belongs to another builder");
}

TEST_CASE("1D blend space: linear between neighbors, clamped at the ends, at any parameter range") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    // Constant clips: hips at x = 0 (idle), 1 (walk), 3 (run).
    const auto still_clip = [&](const char* name, float x, float stiffness) {
        anim::ClipBuilder builder{skeleton, name};
        builder.translation("hips", {{0.0f, Vec3{x, 1, 0}}}).stiffness("head", {{0.0f, stiffness}});
        return *builder.build();
    };
    const anim::Clip idle = still_clip("idle", 0.0f, 1.0f);
    const anim::Clip walk = still_clip("walk", 1.0f, 0.5f);
    const anim::Clip run = still_clip("run", 3.0f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed");
    const anim::Program program =
        compile(m, m.blend_space(speed, {{0.0f, m.clip(idle)}, {1.5f, m.clip(walk)}, {4.0f, m.clip(run)}}));
    CHECK(program.blend_space_count() == 1);
    CHECK(program.stack_depth() == 3);

    anim::ProgramState state{program};
    anim::Pose pose{skeleton};
    const anim::JointIndex hips = joint(skeleton, "hips");
    const anim::JointIndex head = joint(skeleton, "head");
    const auto hips_x_at = [&](float value) {
        state.set(speed, value);
        state.evaluate(pose);
        return pose.translations()[hips].x;
    };
    CHECK(hips_x_at(0.0f) == doctest::Approx(0.0f));
    CHECK(hips_x_at(0.75f) == doctest::Approx(0.5f));
    CHECK(hips_x_at(1.5f) == doctest::Approx(1.0f));
    CHECK(hips_x_at(2.75f) == doctest::Approx(2.0f));
    CHECK(hips_x_at(4.0f) == doctest::Approx(3.0f));
    CHECK(hips_x_at(-2.0f) == doctest::Approx(0.0f)); // below the first sample
    CHECK(hips_x_at(9.0f) == doctest::Approx(3.0f));  // above the last
    state.set(speed, 2.75f);
    state.evaluate(pose);
    CHECK(pose.stiffness()[head] == doctest::Approx(0.25f));

    std::array<float, 3> weights{};
    state.set(speed, 0.75f);
    state.blend_space_weights(0, weights);
    CHECK(weights[0] == doctest::Approx(0.5f));
    CHECK(weights[1] == doctest::Approx(0.5f));
    CHECK(weights[2] == doctest::Approx(0.0f));
}

TEST_CASE("2D blend space: each sample alone at its position, smooth normalized weights everywhere") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const auto still_clip = [&](const char* name, Vec3 hips) {
        anim::ClipBuilder builder{skeleton, name};
        builder.translation("hips", {{0.0f, hips}});
        return *builder.build();
    };
    // A 3x3 grid (cocircular points everywhere: triangulations struggle, gradient bands do not) plus an extra point.
    std::vector<anim::Clip> clips;
    std::vector<math::Vec2> positions;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            positions.push_back({static_cast<float>(x), static_cast<float>(y)});
        }
    }
    positions.push_back({0.3f, 0.6f});
    clips.reserve(positions.size());
    for (const math::Vec2 position : positions) {
        clips.push_back(still_clip("grid", Vec3{position.x, 1, position.y}));
    }
    anim::MotionBuilder m{skeleton};
    const anim::Param x = m.param("x");
    const anim::Param y = m.param("y");
    std::vector<anim::BlendSample2D> samples;
    for (std::size_t i = 0; i < clips.size(); ++i) {
        samples.push_back({positions[i], m.clip(clips[i])});
    }
    const anim::Program program = compile(m, m.blend_space(x, y, samples));
    anim::ProgramState state{program};
    anim::Pose pose{skeleton};
    const anim::JointIndex hips = joint(skeleton, "hips");
    std::array<float, 10> weights{};

    for (std::size_t i = 0; i < positions.size(); ++i) {
        state.set(x, positions[i].x);
        state.set(y, positions[i].y);
        state.blend_space_weights(0, weights);
        for (std::size_t j = 0; j < positions.size(); ++j) {
            CHECK(weights[j] == doctest::Approx(i == j ? 1.0f : 0.0f));
        }
        state.evaluate(pose);
        CHECK(math::approx_equal(pose.translations()[hips], Vec3{positions[i].x, 1, positions[i].y}));
    }

    bytee::tests::Random random;
    for (int i = 0; i < 500; ++i) {
        const math::Vec2 point{random.uniform(-1.5f, 1.5f), random.uniform(-1.5f, 1.5f)};
        state.set(x, point.x);
        state.set(y, point.y);
        state.blend_space_weights(0, weights);
        float total = 0.0f;
        for (const float weight : weights) {
            CHECK(weight >= 0.0f);
            total += weight;
        }
        CHECK(total == doctest::Approx(1.0f));
        // Inside the grid, the blended position stays close to the point (gradient bands are not exactly linear
        // precision, but near it on regular grids).
        state.evaluate(pose);
        const Vec3 hips_position = pose.translations()[hips];
        if (math::abs(point.x) <= 1.0f && math::abs(point.y) <= 1.0f) {
            CHECK(math::abs(hips_position.x - point.x) < 0.35f);
            CHECK(math::abs(hips_position.z - point.y) < 0.35f);
        }
    }
}

TEST_CASE("Blend spaces nest inside other motions and report bad samples") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 1.0f);
    const anim::Motion space = m.blend_space(speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}});
    const anim::Motion single = m.blend_space(speed, {{0.5f, m.rest()}});
    const anim::Program program = compile(m, blend(space, single, 0.0f));
    anim::ProgramState state{program};
    state.update(0.5f);
    anim::Pose pose{skeleton};
    state.evaluate(pose);
    CHECK(pose.translations()[joint(skeleton, "hips")].x == doctest::Approx(2.0f)); // run at 0.5 s

    const auto error_of = [&](auto&& build) {
        anim::MotionBuilder builder{skeleton};
        const anim::Result<anim::Program> result = builder.compile(build(builder));
        REQUIRE_FALSE(result.has_value());
        return result.error().message;
    };
    CHECK(error_of([&](anim::MotionBuilder& b) {
              return b.blend_space(b.param("s"), std::span<const anim::BlendSample>{});
          }) == "blend space without samples");
    CHECK(error_of([&](anim::MotionBuilder& b) {
              return b.blend_space(b.param("s"), {{1.0f, b.rest()}, {1.0f, b.rest()}});
          }) == "blend space samples 0 and 1 share a position");
    CHECK(error_of([&](anim::MotionBuilder& b) { return b.blend_space(anim::Param{7}, {{1.0f, b.rest()}}); }) ==
          "blend space uses an unknown parameter");
}

TEST_CASE("Samples with zero weight are skipped, nested blend spaces included, without disturbing the stack") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const auto still_clip = [&](const char* name, float x) {
        anim::ClipBuilder builder{skeleton, name};
        builder.translation("hips", {{0.0f, Vec3{x, 1, 0}}});
        return *builder.build();
    };
    const anim::Clip a = still_clip("a", 1.0f);
    const anim::Clip b = still_clip("b", 2.0f);
    const anim::Clip c = still_clip("c", 10.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Param outer = m.param("outer");
    const anim::Param inner = m.param("inner", 0.5f);
    const anim::Motion inner_space = m.blend_space(inner, {{0.0f, m.clip(a)}, {1.0f, m.clip(b)}});
    // The outer space's first sample is itself a blend space; its last sample a blend of a clip and the rest pose.
    const anim::Motion motion =
        m.blend_space(outer, {{0.0f, inner_space}, {1.0f, m.clip(c)}, {2.0f, blend(m.clip(a), m.rest(), 0.0f)}});
    const anim::Program program = compile(m, additive(motion, m.rest(), 0.0f));
    anim::ProgramState state{program};
    anim::Pose pose{skeleton};
    const anim::JointIndex hips = joint(skeleton, "hips");
    const auto hips_x_at = [&](float value) {
        state.set(outer, value);
        state.evaluate(pose);
        return pose.translations()[hips].x;
    };
    CHECK(hips_x_at(0.0f) == doctest::Approx(1.5f));  // only the inner space (a / b halfway)
    CHECK(hips_x_at(1.0f) == doctest::Approx(10.0f)); // the inner space is skipped entirely
    CHECK(hips_x_at(0.5f) == doctest::Approx(5.75f)); // halfway between them
    CHECK(hips_x_at(2.0f) == doctest::Approx(1.0f));  // the last sample alone
    CHECK(hips_x_at(1.5f) == doctest::Approx(5.5f));
    state.set(inner, 1.0f);
    CHECK(hips_x_at(0.0f) == doctest::Approx(2.0f));
}

TEST_CASE("Parameters and masks are strong ids; invalid ids are reported") {
    static_assert(!std::is_convertible_v<anim::Param, anim::Mask>);
    static_assert(!std::is_convertible_v<std::uint32_t, anim::Param>);
    CHECK_FALSE(anim::Param{}.is_valid());
    CHECK(anim::Param{3}.index() == 3);
    CHECK(anim::Param{3} == anim::Param{3});

    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const auto error_of = [&](auto&& build) {
        anim::MotionBuilder m{skeleton};
        const anim::Result<anim::Program> program = m.compile(build(m));
        REQUIRE_FALSE(program.has_value());
        return program.error().message;
    };
    CHECK(error_of([](anim::MotionBuilder& m) { return blend(m.rest(), m.rest(), anim::Param{}); }) ==
          "blend weight uses an unknown parameter");
    CHECK(error_of([](anim::MotionBuilder& m) { return additive(m.rest(), m.rest(), 1.0f, anim::Mask{}); }) ==
          "additive uses an unknown mask");

    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 0.5f);
    const anim::Program program = compile(m, blend(m.rest(), m.rest(), speed));
    CHECK(program.find_param("speed") == speed);
    CHECK_FALSE(program.find_param("direction").has_value());
}

TEST_CASE("clip_weights and joint_delta follow the program like the pose, skipped samples included") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f); // hips: 2 m/s along x
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);   // hips: 4 m/s
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 0.5f);
    // Clip slots: 0 walk, 1 run, 2 walk, 3 run (the third sample), 4 the additive layer (walk).
    const anim::Motion space = m.blend_space(
        speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}, {2.0f, blend(m.clip(walk), m.clip(run), 0.25f)}});
    const anim::Program program = compile(m, additive(space, m.clip(walk), 0.5f));
    REQUIRE(program.clip_count() == 5);
    anim::ProgramState state{program};
    state.update(0.25f);
    const anim::JointIndex hips = joint(skeleton, "hips");
    std::array<float, 5> weights{};

    state.clip_weights(weights); // the third sample is skipped
    CHECK(weights[0] == doctest::Approx(0.5f));
    CHECK(weights[1] == doctest::Approx(0.5f));
    CHECK(weights[2] == 0.0f);
    CHECK(weights[3] == 0.0f);
    CHECK(weights[4] == doctest::Approx(0.5f));
    // Walk 0.5 m and run 1 m blended halfway, plus half the layer's 0.5 m.
    CHECK(state.joint_delta(hips).translation.x == doctest::Approx(1.0f));

    state.set(speed, 2.0f); // only the third sample: walk 0.75, run 0.25
    state.clip_weights(weights);
    CHECK(weights[0] == 0.0f);
    CHECK(weights[1] == 0.0f);
    CHECK(weights[2] == doctest::Approx(0.75f));
    CHECK(weights[3] == doctest::Approx(0.25f));
    CHECK(weights[4] == doctest::Approx(0.5f));
    CHECK(state.joint_delta(hips).translation.x == doctest::Approx(0.625f + 0.25f));
}
