// clip_annotations.hpp through Clip: with_annotations replaces every annotation, with_events and with_contacts
// replace their part and keep the rest; all of them sort, validate, and leave the keys alone. (Phase and contacts
// detection: test_contacts.cpp.)

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/clip.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <limits>
#include <utility>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Vec3;

namespace {

// A 1 s clip with keys (the hips rise), an event and nothing else annotated.
anim::Clip rising_clip(const anim::Skeleton& skeleton) {
    anim::ClipBuilder builder{skeleton, "rise"};
    builder.translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{0, 2, 0}}}).event("start", 0.0f);
    const anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    return *clip;
}

anim::Error annotation_error(const anim::Clip& clip, anim::ClipAnnotations annotations) {
    const anim::Result<anim::Clip> annotated = clip.with_annotations(std::move(annotations));
    REQUIRE_FALSE(annotated.has_value());
    CHECK(annotated.error().code == anim::ErrorCode::InvalidData);
    return annotated.error();
}

} // namespace

TEST_CASE("with_annotations replaces every annotation, sorted, and keeps the keys") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = rising_clip(skeleton);
    const anim::Result<anim::Clip> annotated = clip.with_annotations({
        .contacts = {{4, 0.5f, 0.6f}, {2, 0.7f, 0.9f}, {2, 0.1f, 0.2f}},
        .sync_markers = {0.1f, 0.7f},
        .events = {{"late", 0.75f}, {"first", 0.25f}, {"second", 0.25f}},
    });
    REQUIRE(annotated.has_value());
    CHECK(annotated->contacts().size() == 3);
    CHECK(annotated->contacts()[0] == anim::Contact{2, 0.1f, 0.2f}); // by joint, then start
    CHECK(annotated->contacts()[1] == anim::Contact{2, 0.7f, 0.9f});
    CHECK(annotated->contacts()[2] == anim::Contact{4, 0.5f, 0.6f});
    CHECK(annotated->sync_markers().size() == 2);
    CHECK(annotated->phase_segments() == 2);
    // By time, stable: "first" and "second" share a time and keep their order. The builder's "start" is replaced.
    CHECK(annotated->annotations().events ==
          std::vector<anim::ClipEvent>{{"first", 0.25f}, {"second", 0.25f}, {"late", 0.75f}});
    // A copy: the keys and the name stay, the original keeps its own annotations.
    CHECK(annotated->name() == "rise");
    CHECK(annotated->duration() == clip.duration());
    CHECK(annotated->key_count() == clip.key_count());
    CHECK(annotated->sample_joint(0, 0.5f) == clip.sample_joint(0, 0.5f));
    CHECK(clip.contacts().empty());
    CHECK(clip.events().size() == 1);

    // Empty annotations clear everything.
    const anim::Result<anim::Clip> cleared = annotated->with_annotations({});
    REQUIRE(cleared.has_value());
    CHECK(cleared->contacts().empty());
    CHECK(cleared->sync_markers().empty());
    CHECK(cleared->events().empty());
}

TEST_CASE("with_annotations rejects invalid annotations with InvalidData") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = rising_clip(skeleton);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(annotation_error(clip, {.contacts = {{11, 0.0f, 0.1f}}}).message ==
          "contact for joint 11 of a 11-joint clip");
    CHECK(annotation_error(clip, {.contacts = {{1, -0.1f, 0.1f}}}).message == "contact time -0.1 outside [0, 1]");
    static_cast<void>(annotation_error(clip, {.contacts = {{1, 0.0f, nan}}}));
    CHECK(annotation_error(clip, {.sync_markers = {0.5f, 0.2f}}).message ==
          "sync markers must be distinct, sorted and in [0, 1) (marker 1 is 0.2)");
    static_cast<void>(annotation_error(clip, {.sync_markers = {0.2f, 0.2f}}));
    static_cast<void>(annotation_error(clip, {.sync_markers = {-0.5f}}));
    static_cast<void>(annotation_error(clip, {.sync_markers = {1.0f}})); // the end is the next loop's start
    CHECK(annotation_error(clip, {.events = {{"", 0.5f}}}).message == "clip 'rise' has an event without a name");
    CHECK(annotation_error(clip, {.events = {{"after", 1.5f}}}).message == "event 'after' at 1.5s is outside [0, 1]");
    static_cast<void>(annotation_error(clip, {.events = {{"never", nan}}}));

    // The ends of the duration are valid times for contacts and events.
    CHECK(clip.with_annotations({.contacts = {{1, 0.0f, 1.0f}}, .events = {{"end", 1.0f}}}).has_value());
}

TEST_CASE("with_events replaces the events and keeps contacts and markers; with_contacts the other way round") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = rising_clip(skeleton);
    const anim::Result<anim::Clip> contacts = clip.with_contacts({{3, 0.2f, 0.4f}}, {0.2f});
    REQUIRE(contacts.has_value());
    CHECK(contacts->annotations().events == clip.annotations().events); // with_contacts keeps the builder's event

    const anim::Result<anim::Clip> events = contacts->with_events({{"b", 0.9f}, {"a", 0.3f}});
    REQUIRE(events.has_value());
    CHECK(events->annotations().events == std::vector<anim::ClipEvent>{{"a", 0.3f}, {"b", 0.9f}});
    CHECK(events->annotations().contacts == contacts->annotations().contacts);
    CHECK(events->annotations().sync_markers == contacts->annotations().sync_markers);
    CHECK(events->sample_joint(0, 0.5f) == clip.sample_joint(0, 0.5f));

    const anim::Result<anim::Clip> none = events->with_events({});
    REQUIRE(none.has_value());
    CHECK(none->events().empty());
    CHECK(none->contacts().size() == 1);

    const anim::Result<anim::Clip> invalid = contacts->with_events({{"late", 2.0f}});
    REQUIRE_FALSE(invalid.has_value());
    CHECK(invalid.error().code == anim::ErrorCode::InvalidData);
    CHECK(contacts->with_contacts({{99, 0.0f, 0.1f}}, {}).error().code == anim::ErrorCode::InvalidData);
}
