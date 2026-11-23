// contacts.hpp and the clip's contacts / sync markers / phase; synced blend spaces.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/contacts.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <cstring>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Vec3;

namespace {

// A 1 s clip of the humanoid where the left foot is planted (local y -0.45, model y 0.1) from 0 to 0.4 s and lifted
// (local y -0.25, model y 0.3) from 0.5 to 0.9 s; the right foot mirrors it half a cycle later.
anim::Clip stepping_clip(const anim::Skeleton& skeleton) {
    anim::ClipBuilder builder{skeleton, "step"};
    builder.duration(1.0f)
        .translation("left_foot", {{0.0f, Vec3{0, -0.45f, 0}},
                                   {0.4f, Vec3{0, -0.45f, 0}},
                                   {0.5f, Vec3{0, -0.25f, 0}},
                                   {0.9f, Vec3{0, -0.25f, 0}},
                                   {1.0f, Vec3{0, -0.45f, 0}}})
        .translation("right_foot", {{0.0f, Vec3{0, -0.25f, 0}},
                                    {0.4f, Vec3{0, -0.25f, 0}},
                                    {0.5f, Vec3{0, -0.45f, 0}},
                                    {0.9f, Vec3{0, -0.45f, 0}},
                                    {1.0f, Vec3{0, -0.25f, 0}}});
    return *builder.build();
}

} // namespace

TEST_CASE("Phase follows the sync markers, wrapping around the loop") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip plain = *anim::ClipBuilder{skeleton, "plain"}.duration(2.0f).build();
    CHECK(plain.phase_segments() == 1);
    CHECK(plain.phase_at(0.5f) == doctest::Approx(0.25f));
    CHECK(plain.time_at_phase(0.25f) == doctest::Approx(0.5f));
    CHECK(plain.time_at_phase(1.25f) == doctest::Approx(0.5f));
    CHECK(plain.segment_duration(0.3f) == 2.0f);

    const anim::Clip marked = *plain.with_contacts({}, {0.5f, 1.5f});
    CHECK(marked.phase_segments() == 2);
    CHECK(marked.phase_at(0.5f) == doctest::Approx(0.0f));
    CHECK(marked.phase_at(1.0f) == doctest::Approx(0.5f));
    CHECK(marked.phase_at(1.5f) == doctest::Approx(1.0f));
    CHECK(marked.phase_at(0.0f) == doctest::Approx(1.5f)); // before the first marker: the wrapped last segment
    CHECK(marked.phase_at(1.9f) == doctest::Approx(1.4f));
    for (float time = 0.0f; time < 2.0f; time += 0.05f) {
        CHECK(marked.time_at_phase(marked.phase_at(time)) == doctest::Approx(time).epsilon(1e-4));
    }
    CHECK(marked.time_at_phase(-0.5f) == doctest::Approx(0.0f)); // phase 1.5
    CHECK(marked.segment_duration(0.2f) == doctest::Approx(1.0f));

    // Unequal segments of the 2 s clip: [0.2, 0.5) and [0.5, 2.2) (wrapping to the next loop's first marker).
    const anim::Clip uneven = *plain.with_contacts({}, {0.2f, 0.5f});
    CHECK(uneven.phase_at(0.35f) == doctest::Approx(0.5f));
    CHECK(uneven.phase_at(0.925f) == doctest::Approx(1.25f));
    CHECK(uneven.phase_at(0.1f) == doctest::Approx(1.0f + 1.6f / 1.7f));
    CHECK(uneven.segment_duration(0.5f) == doctest::Approx(0.3f));
    CHECK(uneven.segment_duration(1.5f) == doctest::Approx(1.7f));
}

TEST_CASE("with_contacts validates, sorts, and in_contact handles wrapping contacts") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = *anim::ClipBuilder{skeleton, "c"}.duration(1.0f).build();
    const anim::Result<anim::Clip> annotated =
        clip.with_contacts({{3, 0.8f, 0.2f}, {1, 0.1f, 0.3f}, {1, 0.0f, 0.05f}}, {0.1f});
    REQUIRE(annotated.has_value());
    REQUIRE(annotated->contacts().size() == 3);
    CHECK(annotated->contacts()[0] == anim::Contact{1, 0.0f, 0.05f});
    CHECK(annotated->contacts()[2] == anim::Contact{3, 0.8f, 0.2f});
    CHECK(annotated->in_contact(3, 0.9f));
    CHECK(annotated->in_contact(3, 0.1f));
    CHECK(annotated->in_contact(3, 1.1f)); // loops
    CHECK_FALSE(annotated->in_contact(3, 0.5f));
    CHECK(annotated->in_contact(1, 0.2f));
    CHECK_FALSE(annotated->in_contact(1, 0.07f));
    CHECK_FALSE(annotated->in_contact(2, 0.2f));

    CHECK(clip.with_contacts({{99, 0.0f, 0.1f}}, {}).error().message == "contact for joint 99 of a 11-joint clip");
    CHECK(clip.with_contacts({{1, 0.0f, 1.5f}}, {}).error().message == "contact time 1.5 outside [0, 1]");
    CHECK_FALSE(clip.with_contacts({}, {0.5f, 0.5f}).has_value());
    CHECK_FALSE(clip.with_contacts({}, {0.7f, 0.5f}).has_value());
    CHECK_FALSE(clip.with_contacts({}, {1.0f}).has_value());
}

TEST_CASE("Feet are found and their contacts detected from the motion") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = stepping_clip(skeleton);
    const std::vector<anim::JointIndex> feet = anim::find_feet(skeleton, clip);
    REQUIRE(feet.size() == 2);
    CHECK(skeleton.name(feet[0]) == "left_foot");
    CHECK(skeleton.name(feet[1]) == "right_foot");

    const std::vector<anim::Contact> contacts = anim::detect_contacts(skeleton, clip, feet);
    REQUIRE(contacts.size() == 2);
    // Left: low below y = 0.15 (a quarter of its 0.2 range), crossing at 0.425 and 0.975 s; one contact over the
    // loop seam. Right: the same half a cycle later.
    constexpr double frame = 1.0 / 60.0;
    CHECK(contacts[0].joint == feet[0]);
    CHECK(contacts[0].start == doctest::Approx(0.975).epsilon(frame));
    CHECK(contacts[0].end == doctest::Approx(0.425).epsilon(frame * 2));
    CHECK(contacts[1].joint == feet[1]);
    CHECK(contacts[1].start == doctest::Approx(0.475).epsilon(frame * 2));
    CHECK(contacts[1].end == doctest::Approx(0.925).epsilon(frame * 2));

    const anim::Result<anim::Clip> annotated = anim::annotate_contacts(skeleton, clip);
    REQUIRE(annotated.has_value());
    CHECK(annotated->contacts().size() == 2);
    REQUIRE(annotated->sync_markers().size() == 1);
    CHECK(annotated->sync_markers()[0] == doctest::Approx(0.975).epsilon(frame)); // the left foot lands
    CHECK(annotated->in_contact(feet[0], 0.2f));
    CHECK_FALSE(annotated->in_contact(feet[0], 0.7f));
    CHECK(annotated->in_contact(feet[1], 0.7f));
}

TEST_CASE("Contacts and markers survive the runtime format; version 1 clips still load") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = *anim::annotate_contacts(skeleton, stepping_clip(skeleton));
    const anim::Result<anim::Clip> loaded = anim::load_clip(anim::save(clip), skeleton);
    REQUIRE(loaded.has_value());
    REQUIRE(loaded->contacts().size() == clip.contacts().size());
    for (std::size_t i = 0; i < clip.contacts().size(); ++i) {
        CHECK(loaded->contacts()[i] == clip.contacts()[i]);
    }
    CHECK(loaded->sync_markers()[0] == clip.sync_markers()[0]);

    // A version 1 blob: no contact / marker / event sections.
    const anim::Clip plain = stepping_clip(skeleton);
    std::vector<std::byte> bytes = anim::save(plain);
    bytes.resize(bytes.size() - 12); // the three empty counts
    const std::uint32_t version = 1;
    std::memcpy(bytes.data() + 4, &version, sizeof(version));
    const anim::Result<anim::Clip> old = anim::load_clip(bytes, skeleton);
    REQUIRE(old.has_value());
    CHECK(old->contacts().empty());
    CHECK(old->key_count() == plain.key_count());
}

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

TEST_CASE("with_annotations replaces all annotations; with_contacts and with_events keep the others") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = *anim::ClipBuilder{skeleton, "c"}.duration(1.0f).build();
    const anim::Result<anim::Clip> annotated = clip.with_annotations({.contacts = {{2, 0.5f, 0.6f}, {1, 0.1f, 0.2f}},
                                                                      .sync_markers = {0.1f, 0.6f},
                                                                      .events = {{"b", 0.9f}, {"a", 0.2f}}});
    REQUIRE(annotated.has_value());
    CHECK(annotated->contacts()[0] == anim::Contact{1, 0.1f, 0.2f});
    CHECK(annotated->events()[0] == anim::ClipEvent{"a", 0.2f});
    CHECK(annotated->annotations().sync_markers.size() == 2);

    const anim::Clip recontacted = *annotated->with_contacts({}, {0.3f});
    CHECK(recontacted.contacts().empty());
    CHECK(recontacted.events().size() == 2);
    const anim::Clip silent = *annotated->with_events({});
    CHECK(silent.events().empty());
    CHECK(silent.contacts().size() == 2);
    CHECK(silent.sync_markers().size() == 2);

    CHECK(clip.with_annotations({.sync_markers = {0.5f, 0.2f}}).error().message ==
          "sync markers must be distinct, sorted and in [0, 1) (marker 1 is 0.2)");
}
