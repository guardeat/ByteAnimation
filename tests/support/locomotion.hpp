#pragma once

// A locomotion setup exercising most of a frame's work: a synced blend space (idle, walk, run with sync markers,
// events and foot contacts), a masked blend with a wave on the upper body, a head-only nod layer, root motion and a
// look-at goal. Used by the allocation and threading tests.

#include "support/joints.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/goals.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace bytee::tests {

// A locomotion cycle of `duration` seconds: the hips move `stride` forward (root motion), the legs swing by `swing`
// radians, the feet land at the two sync markers, each step has an event and each foot a contact.
inline anim::Clip cycle_clip(const anim::Skeleton& skeleton, std::string name, float duration, float stride,
                             float swing) {
    const float half = duration * 0.5f;
    const math::Quat forward = math::from_axis_angle(math::axis::x, swing);
    const math::Quat back = math::from_axis_angle(math::axis::x, -swing);
    anim::ClipBuilder builder{skeleton, std::move(name)};
    builder.translation("hips", {{0.0f, math::Vec3{0, 1, 0}}, {duration, math::Vec3{0, 1, stride}}})
        .rotation("left_leg", {{0.0f, forward}, {half, back}, {duration, forward}})
        .rotation("right_leg", {{0.0f, back}, {half, forward}, {duration, back}})
        .event("left_step", 0.1f * duration)
        .event("right_step", half + 0.1f * duration);
    const anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    const anim::Result<anim::Clip> annotated = clip->with_contacts(
        {{joint(skeleton, "left_foot"), 0.0f, 0.4f * duration}, {joint(skeleton, "right_foot"), half, 0.9f * duration}},
        {0.0f, half});
    REQUIRE(annotated.has_value());
    return *annotated;
}

// A clip turning `joint` about `axis` from 0 to `angle` and back over `duration` seconds.
inline anim::Clip sway_clip(const anim::Skeleton& skeleton, std::string name, std::string_view joint, math::Vec3 axis,
                            float angle, float duration) {
    anim::ClipBuilder builder{skeleton, std::move(name)};
    builder.rotation(
        joint, {{0.0f, math::Quat{}}, {duration * 0.5f, math::from_axis_angle(axis, angle)}, {duration, math::Quat{}}});
    const anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    return *clip;
}

// A synced blend space by "speed" (m/s: idle 0, walk 1.5, run 4), with `wave` blended over the upper body by "wave".
inline anim::Program compile_locomotion(const anim::Skeleton& skeleton, const anim::Clip& idle, const anim::Clip& walk,
                                        const anim::Clip& run, const anim::Clip& wave) {
    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 1.0f);
    const anim::Param wave_weight = m.param("wave", 0.5f);
    const anim::Motion move =
        m.blend_space(speed, {{0.0f, m.clip(idle)}, {1.5f, m.clip(walk)}, {4.0f, m.clip(run)}}, {.sync = true});
    anim::Result<anim::Program> compiled = m.compile(blend(move, m.clip(wave), wave_weight, m.subtree_mask("spine")));
    REQUIRE(compiled.has_value());
    return *std::move(compiled);
}

// A program playing `clip` alone.
inline anim::Program compile_clip(const anim::Skeleton& skeleton, const anim::Clip& clip) {
    anim::MotionBuilder m{skeleton};
    anim::Result<anim::Program> compiled = m.compile(m.clip(clip));
    REQUIRE(compiled.has_value());
    return *std::move(compiled);
}

// The skeleton, clips and compiled programs: shared, immutable, built once. Programs point to the skeleton and the
// clips, so it can be neither copied nor moved.
struct Locomotion {
    anim::Skeleton skeleton = humanoid();
    anim::Clip idle = sway_clip(skeleton, "idle", "spine", math::axis::z, 0.05f, 2.0f);
    anim::Clip walk = cycle_clip(skeleton, "walk", 1.0f, 1.5f, 0.4f);
    anim::Clip run = cycle_clip(skeleton, "run", 0.6f, 2.4f, 0.7f);
    anim::Clip wave = sway_clip(skeleton, "wave", "right_arm", math::axis::x, 1.2f, 0.8f);
    anim::Clip nod = sway_clip(skeleton, "nod", "head", math::axis::x, 0.3f, 1.2f);
    // Parameters "speed" (m/s, the blend space) and "wave" (the upper body blend).
    anim::Program program = compile_locomotion(skeleton, idle, walk, run, wave);
    anim::Program nod_program = compile_clip(skeleton, nod);

    Locomotion() = default;
    Locomotion(const Locomotion&) = delete;
    Locomotion& operator=(const Locomotion&) = delete;

    // Plays the program with a head-only nod layer and a look-at goal on `character` (made for `skeleton`).
    void set_up(anim::Character& character) const {
        REQUIRE(character.play(program).has_value());
        std::vector<float> head_only(skeleton.joint_count(), 0.0f);
        head_only[joint(skeleton, "head")] = 1.0f;
        REQUIRE(character.add_layer("nod", nod_program, {.weight = 0.7f, .mask = std::move(head_only)}).has_value());
        const anim::Result<anim::LookAtGoal> look = anim::look_at_goal(skeleton, "head");
        REQUIRE(look.has_value());
        const anim::GoalId id = character.add_goal(*look);
        std::get<anim::LookAtGoal>(character.goal(id)).target.target = math::Vec3{2, 1.6f, 3};
    }
};

} // namespace bytee::tests
