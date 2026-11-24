// Death test cases for motion builders, programs and program states.

#include "cases.hpp"
#include "fixtures.hpp"

#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <array>

namespace anim = bytee::anim;

namespace bytee::tests::death {

namespace {

anim::Program compiled(const anim::MotionBuilder& builder, anim::Motion output) {
    return *builder.compile(output);
}

} // namespace

// Combining motions of two different builders.
void motion_other_builder() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder first{skeleton};
    anim::MotionBuilder second{skeleton};
    static_cast<void>(blend(first.rest(), second.rest(), 0.5f));
}

void additive_other_builder() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder first{skeleton};
    anim::MotionBuilder second{skeleton};
    static_cast<void>(additive(first.rest(), second.rest()));
}

void blend_space_other_builder() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder first{skeleton};
    anim::MotionBuilder second{skeleton};
    const auto speed = first.param("speed");
    static_cast<void>(first.blend_space(speed, {{0.0f, first.rest()}, {1.0f, second.rest()}}));
}

void blend_empty_motion() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    static_cast<void>(blend(anim::Motion{}, builder.rest(), 0.5f));
}

void additive_empty_motion() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    static_cast<void>(additive(anim::Motion{}, builder.rest()));
}

void program_clip_slot_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    const anim::Clip clip = rest_clip(skeleton, "walk");
    anim::MotionBuilder builder{skeleton};
    const anim::Program program = compiled(builder, builder.clip(clip));
    static_cast<void>(program.clip(1));
}

void program_param_name_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    const auto speed = builder.param("speed");
    const anim::Program program = compiled(builder, builder.blend(builder.rest(), builder.rest(), speed));
    static_cast<void>(program.param_name(anim::ParamId{3}));
}

// A parameter of another program, whose index this program does not have.
void param_of_other_program() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    static_cast<void>(builder.param("speed"));
    const anim::Program program = compiled(builder, builder.rest());
    anim::MotionBuilder other{skeleton};
    static_cast<void>(other.param("speed"));
    const auto turn = other.param("turn");
    anim::ProgramState state{program};
    state.set(turn, 1.0f);
}

void clip_time_slot_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    const anim::Clip clip = rest_clip(skeleton, "walk");
    anim::MotionBuilder builder{skeleton};
    const anim::Program program = compiled(builder, builder.clip(clip));
    anim::ProgramState state{program};
    state.set_clip_time(2, 0.5f);
}

void evaluate_pose_mismatch() {
    const anim::Skeleton skeleton = chain_skeleton(2);
    anim::MotionBuilder builder{skeleton};
    const anim::Program program = compiled(builder, builder.rest());
    anim::ProgramState state{program};
    anim::Pose pose{chain_skeleton(1)};
    state.evaluate(pose);
}

void blend_space_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    const auto speed = builder.param("speed");
    const anim::Program program =
        compiled(builder, builder.blend_space(speed, {{0.0f, builder.rest()}, {1.0f, builder.rest()}}));
    const anim::ProgramState state{program};
    std::array<float, 2> weights{};
    state.blend_space_weights(1, weights);
}

void blend_space_weights_too_few() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::MotionBuilder builder{skeleton};
    const auto speed = builder.param("speed");
    const anim::Program program = compiled(
        builder, builder.blend_space(speed, {{0.0f, builder.rest()}, {1.0f, builder.rest()}, {2.0f, builder.rest()}}));
    const anim::ProgramState state{program};
    std::array<float, 1> weights{};
    state.blend_space_weights(0, weights);
}

void clip_weights_too_few() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    const anim::Clip walk = rest_clip(skeleton, "walk");
    const anim::Clip run = rest_clip(skeleton, "run");
    anim::MotionBuilder builder{skeleton};
    const anim::Program program = compiled(builder, builder.blend(builder.clip(walk), builder.clip(run), 0.5f));
    anim::ProgramState state{program};
    std::array<float, 1> weights{};
    state.clip_weights(weights);
}

} // namespace bytee::tests::death
