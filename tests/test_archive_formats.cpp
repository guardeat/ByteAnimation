// archive.hpp, the format itself: annotations through save / load, stable bytes, and golden files of every version
// the loader accepts.
//
// The golden files in tests/data were written byte by byte by a one-off script from the layout documented in
// src/archive.cpp, not by the library's writer (so they pin the format, not the writer's current output). All values
// are little-endian u32 / u16 / u64 / f32; strings are a u32 length and the characters.
//   skeleton_v1.bsk, skeleton_v3.bsk: "BYSK", version 1 / 3, 2 joints:
//     "root", parent 0xFFFF, translation (0, 1, 0), rotation (0, 0, 0, 1), scale (1, 1, 1);
//     "tip", parent 0, translation (0, 0.5, 0), rotation (0.5, 0.5, 0.5, 0.5), scale (1, 1, 1).
//   clip_v1.bcl, clip_v2.bcl, clip_v3.bcl: "BYCL", version 1 / 2 / 3, name "wave", duration 1, the skeleton's
//     fingerprint (FNV-1a, computed by the script as in Skeleton), 2 joints, then the channels (key count, offsets,
//     interpolation per joint, times, values):
//     translation: root linear (0: (0, 1, 0)) (1: (0, 2, 0)); tip step (0: rest)
//     rotation:    root step (0: rest); tip step (0: (0, 0, 0, 1)) (0.5: (0.5, 0.5, 0.5, 0.5))
//     scale:       root and tip step (0: rest)
//     stiffness:   root step (0: 1); tip linear (0: 1) (1: 0.25)
//     version 2 adds 1 contact (joint 1, 0.25 to 0.75) and 2 sync markers (0, 0.5); version 3 adds 1 event
//     ("step", 0.25).
// Every value is exact in float and every rotation exactly unit length, so loading changes no bit.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

constexpr Quat k_tip_rotation{0.5f, 0.5f, 0.5f, 0.5f};

std::vector<std::byte> golden(const char* name) {
    anim::Result<std::vector<std::byte>> bytes =
        anim::read_file(std::filesystem::path{BYTEE_ANIM_TEST_DATA_DIR} / name);
    REQUIRE_MESSAGE(bytes.has_value(), bytes.error().message);
    return *std::move(bytes);
}

// The skeleton of the golden files, built in code.
anim::Skeleton golden_skeleton() {
    anim::SkeletonBuilder builder;
    builder.add({.name = "root", .rest = {.translation = {0, 1, 0}}})
        .add({.name = "tip", .parent = "root", .rest = {.translation = {0, 0.5f, 0}, .rotation = k_tip_rotation}});
    return *builder.build();
}

// The clip of the golden files, built in code with the annotations of `version`.
anim::Clip golden_clip(const anim::Skeleton& skeleton, int version) {
    anim::ClipBuilder builder{skeleton, "wave"};
    builder.duration(1.0f)
        .translation("root", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{0, 2, 0}}})
        .rotation("tip", {{0.0f, Quat{}}, {0.5f, k_tip_rotation}}, anim::Interpolation::Step)
        .stiffness("tip", {{0.0f, 1.0f}, {1.0f, 0.25f}});
    if (version >= 3) {
        builder.event("step", 0.25f);
    }
    const anim::Clip clip = *builder.build();
    if (version < 2) {
        return clip;
    }
    return *clip.with_contacts({{.joint = 1, .start = 0.25f, .end = 0.75f}}, {0.0f, 0.5f});
}

void check_same_annotations(const anim::Clip& a, const anim::Clip& b) {
    CHECK(a.annotations().contacts == b.annotations().contacts);
    CHECK(a.annotations().sync_markers == b.annotations().sync_markers);
    CHECK(a.annotations().events == b.annotations().events);
}

// A humanoid clip with every kind of annotation: a wrapping contact, and events at equal times (their order is kept).
anim::Clip annotated_clip(const anim::Skeleton& skeleton) {
    anim::ClipBuilder builder{skeleton, "walk"};
    builder.duration(1.2f)
        .translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.2f, Vec3{0, 1, 1.5f}}})
        .rotation("left_knee", {{0.0f, Quat{}}, {0.6f, math::from_axis_angle(math::axis::x, 0.7f)}})
        .event("left_step", 0.1f)
        .event("right_step", 0.7f)
        .event("breath", 0.7f);
    const anim::JointIndex left_foot = *skeleton.find_joint("left_foot");
    const anim::JointIndex right_foot = *skeleton.find_joint("right_foot");
    return *builder.build()->with_contacts(
        {{.joint = left_foot, .start = 0.0f, .end = 0.5f}, {.joint = right_foot, .start = 1.0f, .end = 0.1f}},
        {0.05f, 0.65f});
}

} // namespace

TEST_CASE("Clip contacts, sync markers and events survive save and load") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = annotated_clip(skeleton);
    REQUIRE(clip.events().size() == 3);
    REQUIRE(clip.contacts().size() == 2);
    const anim::Result<anim::Clip> loaded = anim::load_clip(anim::save(clip), skeleton);
    REQUIRE(loaded.has_value());
    check_same_annotations(*loaded, clip);
    CHECK(loaded->events()[1].name == "right_step");
    CHECK(loaded->events()[2].name == "breath");
}

TEST_CASE("Saving a loaded skeleton or clip gives the same bytes") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::vector<std::byte> skeleton_bytes = anim::save(skeleton);
    const anim::Result<anim::Skeleton> loaded_skeleton = anim::load_skeleton(skeleton_bytes);
    REQUIRE(loaded_skeleton.has_value());
    CHECK(anim::save(*loaded_skeleton) == skeleton_bytes);

    const std::vector<std::byte> clip_bytes = anim::save(annotated_clip(skeleton));
    const anim::Result<anim::Clip> loaded_clip = anim::load_clip(clip_bytes, *loaded_skeleton);
    REQUIRE(loaded_clip.has_value());
    CHECK(anim::save(*loaded_clip) == clip_bytes);
}

TEST_CASE("The current format's golden files load with their content and are what save writes today") {
    const std::vector<std::byte> skeleton_bytes = golden("skeleton_v3.bsk");
    const std::vector<std::byte> clip_bytes = golden("clip_v3.bcl");
    const anim::Skeleton expected = golden_skeleton();

    const anim::Result<anim::Skeleton> skeleton = anim::load_skeleton(skeleton_bytes);
    REQUIRE(skeleton.has_value());
    REQUIRE(skeleton->joint_count() == 2);
    CHECK(skeleton->name(0) == "root");
    CHECK(skeleton->name(1) == "tip");
    CHECK(skeleton->is_root(0));
    CHECK(skeleton->parent(1) == 0);
    CHECK(skeleton->rest_pose()[1] == expected.rest_pose()[1]);
    CHECK(skeleton->fingerprint() == expected.fingerprint());
    CHECK(anim::save(expected) == skeleton_bytes);

    const anim::Result<anim::Clip> clip = anim::load_clip(clip_bytes, *skeleton);
    REQUIRE(clip.has_value());
    CHECK(clip->name() == "wave");
    CHECK(clip->duration() == 1.0f);
    CHECK(clip->sample_joint(0, 0.5f).translation == Vec3{0, 1.5f, 0});
    CHECK(clip->sample_joint(1, 0.25f).rotation == Quat{});
    CHECK(clip->sample_joint(1, 0.75f).rotation == k_tip_rotation);
    check_same_annotations(*clip, golden_clip(expected, 3));
    CHECK(anim::save(golden_clip(expected, 3)) == clip_bytes);
}

TEST_CASE("Version 1 and 2 files still load; the annotations they lack are empty") {
    const anim::Skeleton expected = golden_skeleton();
    const anim::Result<anim::Skeleton> skeleton = anim::load_skeleton(golden("skeleton_v1.bsk"));
    REQUIRE(skeleton.has_value());
    CHECK(skeleton->fingerprint() == expected.fingerprint());
    CHECK(anim::save(*skeleton) == golden("skeleton_v3.bsk"));

    // Loaded old clips are complete clips: saving them writes the current version with what they had.
    for (const int version : {1, 2}) {
        CAPTURE(version);
        const std::string name = "clip_v" + std::to_string(version) + ".bcl";
        const anim::Result<anim::Clip> clip = anim::load_clip(golden(name.c_str()), *skeleton);
        REQUIRE(clip.has_value());
        CHECK(clip->events().empty());
        CHECK(clip->contacts().size() == (version >= 2 ? 1u : 0u));
        CHECK(clip->sync_markers().size() == (version >= 2 ? 2u : 0u));
        const anim::Clip built = golden_clip(expected, version);
        check_same_annotations(*clip, built);
        CHECK(clip->sample_joint(0, 0.5f) == built.sample_joint(0, 0.5f));
        CHECK(anim::save(*clip) == anim::save(built));
    }
}
