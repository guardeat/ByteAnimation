// program.hpp / motion.hpp accessors: what a program tells about itself (skeleton, clips, instructions), weights and
// motion handles, how far each clip moved in an update (clip_advance), and copying and moving program states.
// (Evaluation: test_motion.cpp; synced blend spaces: test_sync.cpp.)

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/programs.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <utility>

namespace anim = bytee::anim;
using bytee::tests::compile;
using bytee::tests::joint;
using bytee::tests::moving_clip;

TEST_CASE("A weight is either a constant or a parameter") {
    constexpr anim::Weight constant{0.25f};
    static_assert(constant.constant() == 0.25f);
    static_assert(!constant.param().has_value());
    constexpr anim::Weight param{anim::ParamId{2}};
    static_assert(param.param() == anim::ParamId{2});
    static_assert(!param.constant().has_value());
    CHECK(anim::Weight{1.0f}.constant() == 1.0f);
    CHECK(anim::Weight{anim::ParamId{0}}.param() == anim::ParamId{0});
}

TEST_CASE("Motions know their builder; builders and programs know their skeleton") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::MotionBuilder m{skeleton};
    CHECK(&m.skeleton() == &skeleton);
    const anim::Motion empty;
    CHECK_FALSE(empty.is_valid());
    CHECK(empty.builder() == nullptr);
    const anim::Motion rest = m.rest();
    CHECK(rest.is_valid());
    CHECK(rest.builder() == &m);

    const anim::Program program = compile(m, rest);
    CHECK(&program.skeleton() == &skeleton);
    CHECK(program.is_for(skeleton));
    CHECK(program.is_for(bytee::tests::humanoid()));                              // an identical skeleton built again
    CHECK_FALSE(program.is_for(bytee::tests::chain(skeleton.joint_count(), {}))); // same size, other hierarchy
}

TEST_CASE("Programs list their clips in sampling order and count their instructions") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::ParamId speed = m.param("speed");

    // Post-order: inputs first, so a blend is its two inputs and then itself.
    const anim::Program blended = compile(m, blend(m.clip(run), m.clip(walk), speed));
    REQUIRE(blended.clip_count() == 2);
    CHECK(&blended.clip(0) == &run);
    CHECK(&blended.clip(1) == &walk);
    CHECK(blended.instruction_count() == 3);

    CHECK(compile(m, m.rest()).instruction_count() == 1);
    CHECK(compile(m, m.clip(walk)).instruction_count() == 1);
    CHECK(compile(m, m.rest()).clip_count() == 0);
    // Base, layer, the rest pose as the reference, the additive itself.
    CHECK(compile(m, additive(m.clip(walk), m.clip(run))).instruction_count() == 4);
    // A blend space: its begin, a skip test before each of its 3 samples, the samples, and the blend itself.
    const anim::Program space =
        compile(m, m.blend_space(speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}, {2.0f, m.clip(walk)}}));
    CHECK(space.instruction_count() == 8);
    CHECK(space.clip_count() == 3);
    CHECK(&space.clip(2) == &walk); // each use of a clip is a slot of its own
}

TEST_CASE("clip_advance: seconds each clip moved in the last update, signed and unwrapped") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f); // 1 s
    anim::MotionBuilder m{skeleton};
    const anim::Motion fast = m.clip(walk, {.speed = 2.0f});
    const anim::Motion backwards = m.clip(walk, {.speed = -1.0f});
    const anim::Motion clamped = m.clip(walk, {.wrap = anim::Wrap::Clamp, .start_time = 0.5f});
    const anim::Program program = compile(m, blend(blend(fast, backwards, 0.5f), clamped, 0.5f));
    anim::ProgramState state{program};
    for (std::size_t slot = 0; slot < 3; ++slot) {
        CHECK(state.clip_advance(slot) == 0.0f); // nothing moved before the first update
    }

    // Binary fractions: every value below is exact.
    state.update(0.25f);
    CHECK(state.clip_advance(0) == 0.5f);   // speed 2
    CHECK(state.clip_advance(1) == -0.25f); // backwards, wrapped to 0.75
    CHECK(state.clip_time(1) == 0.75f);
    CHECK(state.clip_advance(2) == 0.25f);
    state.update(0.75f);
    CHECK(state.clip_advance(0) == 1.5f); // 0.5 -> 2.0: one and a half clips, not the wrapped 0 -> 0
    CHECK(state.clip_time(0) == 0.0f);
    CHECK(state.clip_advance(1) == -0.75f);
    CHECK(state.clip_advance(2) == 0.25f); // 0.75 -> 1.0: a clamped clip moves only up to its end
    state.update(0.5f);
    CHECK(state.clip_advance(2) == 0.0f); // and then stays
    CHECK(state.clip_time(2) == 1.0f);

    state.reset();
    CHECK(state.clip_advance(0) == 0.0f);
}

TEST_CASE("clip_advance of a synced blend space's clips follows the cycle across the loop") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f); // 1 s, no markers: 1 cycle per second
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::ParamId speed = m.param("speed");
    const anim::Program program =
        compile(m, m.blend_space(speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}}, {.sync = true}));
    anim::ProgramState state{program};
    state.update(0.75f);
    CHECK(state.clip_advance(0) == 0.75f);
    CHECK(state.clip_advance(1) == 0.75f); // in step, though its weight is 0
    state.update(0.5f);                    // cycle 0.75 -> 1.25: wraps to 0.25
    CHECK(state.clip_time(0) == 0.25f);
    CHECK(state.clip_advance(0) == 0.5f);
    CHECK(state.clip_advance(1) == 0.5f);
}

TEST_CASE("Program states copy their clocks and parameters, then go their own way; moves keep them") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = moving_clip(skeleton, "walk", 2.0f, 0.4f, 1.0f);
    const anim::Clip run = moving_clip(skeleton, "run", 4.0f, 1.2f, 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::ParamId speed = m.param("speed");
    const anim::Program program = compile(m, blend(m.clip(walk), m.clip(run), speed));
    const anim::Program other = compile(m, m.clip(walk));
    const anim::JointIndex hips = joint(skeleton, "hips");
    const auto hips_x = [&](anim::ProgramState& state) {
        anim::Pose pose{skeleton};
        state.evaluate(pose);
        return pose.translations()[hips].x;
    };

    anim::ProgramState original{program};
    original.set(speed, 1.0f);
    original.update(0.25f);
    anim::ProgramState copy{original};
    CHECK(&copy.program() == &program);
    CHECK(copy.get(speed) == 1.0f);
    CHECK(copy.clip_time(1) == 0.25f);
    CHECK(copy.clip_advance(1) == 0.25f);
    CHECK(hips_x(copy) == hips_x(original)); // run at 0.25 s: x = 1
    copy.update(0.25f);
    copy.set(speed, 0.0f);
    CHECK(original.clip_time(0) == 0.25f); // the original did not move
    CHECK(original.get(speed) == 1.0f);

    anim::ProgramState assigned{other};
    CHECK(&assigned.program() == &other);
    assigned = original; // takes the program too
    CHECK(&assigned.program() == &program);
    CHECK(assigned.get(speed) == 1.0f);
    CHECK(assigned.clip_time(0) == 0.25f);

    anim::ProgramState moved{std::move(assigned)};
    CHECK(&moved.program() == &program);
    CHECK(moved.clip_time(0) == 0.25f);
    CHECK(hips_x(moved) == hips_x(original));
    anim::ProgramState target{other};
    target = std::move(moved);
    CHECK(&target.program() == &program);
    CHECK(target.get(speed) == 1.0f);
}
