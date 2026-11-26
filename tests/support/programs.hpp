#pragma once

// Small clips and compiling programs in tests.

#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <utility>

namespace bytee::tests {

// Two-key clips over 1 s on the humanoid: "hips" moves from x = 0 to x = `distance`, "spine" turns about Y to
// `angle`, "head" stiffness goes from 1 to `stiffness`.
inline anim::Clip moving_clip(const anim::Skeleton& skeleton, const char* name, float distance, float angle,
                              float stiffness) {
    anim::ClipBuilder builder{skeleton, name};
    builder.translation("hips", {{0.0f, math::Vec3{0, 1, 0}}, {1.0f, math::Vec3{distance, 1, 0}}})
        .rotation("spine", {{0.0f, math::Quat{}}, {1.0f, math::from_axis_angle(math::axis::y, angle)}})
        .stiffness("head", {{0.0f, 1.0f}, {1.0f, stiffness}});
    anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    return *std::move(clip);
}

// The compiled program; the test fails with the compile error otherwise.
inline anim::Program compile(const anim::MotionBuilder& builder, anim::Motion output) {
    anim::Result<anim::Program> program = builder.compile(output);
    if (!program) {
        FAIL(program.error().message);
    }
    return *std::move(program);
}

// A program playing `clip` alone.
inline anim::Program compile_clip(const anim::Skeleton& skeleton, const anim::Clip& clip) {
    anim::MotionBuilder m{skeleton};
    return compile(m, m.clip(clip));
}

} // namespace bytee::tests
