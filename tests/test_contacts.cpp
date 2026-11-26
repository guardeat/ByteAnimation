// contacts.hpp and the clip's contacts / sync markers / phase (synced blend spaces: test_sync.cpp).

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/contacts.hpp>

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

TEST_CASE("sync_markers_from: one marker per landing of the joint, sorted and distinct") {
    // Unsorted, with another joint's contacts in between and two contacts starting at the same time.
    const std::vector<anim::Contact> contacts{
        {2, 0.6f, 0.8f}, {5, 0.1f, 0.2f}, {2, 0.9f, 0.1f}, {2, 0.1f, 0.3f}, {2, 0.6f, 0.7f}};
    CHECK(anim::sync_markers_from(contacts, 2) == std::vector<float>{0.1f, 0.6f, 0.9f});
    CHECK(anim::sync_markers_from(contacts, 5) == std::vector<float>{0.1f});
    CHECK(anim::sync_markers_from(contacts, 3).empty()); // never lands
    CHECK(anim::sync_markers_from({}, 2).empty());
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
