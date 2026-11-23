// Synced blend spaces: clips that are direct samples share one cycle position (phase sync).

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

namespace anim = bytee::anim;

TEST_CASE("A synced blend space keeps its clips in phase at a blended rate") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk_plain = *anim::ClipBuilder{skeleton, "walk"}.duration(1.0f).build();
    const anim::Clip run_plain = *anim::ClipBuilder{skeleton, "run"}.duration(0.5f).build();
    const anim::Clip walk = *walk_plain.with_contacts({}, {0.25f}); // the foot lands at 0.25 s
    const anim::Clip run = *run_plain.with_contacts({}, {0.1f});    // ... and at 0.1 s

    anim::MotionBuilder m{skeleton};
    const anim::Param speed = m.param("speed", 0.5f);
    const anim::Motion synced = m.blend_space(speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}}, {.sync = true});
    const anim::Motion free = m.blend_space(speed, {{0.0f, m.clip(walk)}, {1.0f, m.clip(run)}});
    const anim::Program program = *m.compile(blend(synced, free, 0.0f));
    REQUIRE(program.clip_count() == 4);
    anim::ProgramState state{program};

    // Both clips start where their foot lands.
    CHECK(state.clip_time(0) == doctest::Approx(0.25f));
    CHECK(state.clip_time(1) == doctest::Approx(0.1f));
    CHECK(state.clip_time(2) == 0.0f); // not synced: its own start time

    // Halfway: 0.5 / 1 s + 0.5 / 0.5 s = 1.5 cycles per second.
    state.update(0.2f);
    CHECK(state.sync_phase(0) == doctest::Approx(0.3f));
    CHECK(state.clip_time(0) == doctest::Approx(0.55f));
    CHECK(state.clip_time(1) == doctest::Approx(0.25f));
    CHECK(walk.phase_at(state.clip_time(0)) == doctest::Approx(run.phase_at(state.clip_time(1))));
    CHECK(state.clip_time(2) == doctest::Approx(0.2f));
    CHECK(state.clip_time(3) == doctest::Approx(0.2f));

    // All walk: one cycle per second.
    state.set(speed, 0.0f);
    state.update(0.1f);
    CHECK(state.sync_phase(0) == doctest::Approx(0.4f));
    // All run: two cycles per second.
    state.set(speed, 1.0f);
    state.update(0.1f);
    CHECK(state.sync_phase(0) == doctest::Approx(0.6f));
    CHECK(walk.phase_at(state.clip_time(0)) == doctest::Approx(run.phase_at(state.clip_time(1))));

    state.set_sync_phase(0, 1.75f);
    CHECK(state.sync_phase(0) == doctest::Approx(0.75f));
    CHECK(state.clip_time(1) == doctest::Approx(0.475f));
    state.reset();
    CHECK(state.sync_phase(0) == 0.0f);
    CHECK(state.clip_time(0) == doctest::Approx(0.25f));
}
