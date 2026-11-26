// archive.hpp: saving and loading skeletons and clips, and rejecting corrupt or mismatched data.

#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <set>
#include <string_view>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

anim::Clip wave_clip(const anim::Skeleton& skeleton) {
    anim::ClipBuilder builder{skeleton, "wave"};
    builder.duration(2.0f)
        .translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{0, 1.1f, 0}}})
        .rotation("right_arm", {{0.0f, Quat{}}, {0.5f, math::from_axis_angle(math::axis::x, 1.0f)}},
                  anim::Interpolation::Step)
        .scale("head", {{0.0f, Vec3{1, 1, 1}}, {2.0f, Vec3{2, 2, 2}}})
        .stiffness("right_arm", {{0.0f, 1.0f}, {1.0f, 0.2f}});
    return *builder.build();
}

void check_same_samples(const anim::Skeleton& skeleton, const anim::Clip& a, const anim::Clip& b) {
    anim::Pose pose_a{skeleton};
    anim::Pose pose_b{skeleton};
    for (float time = -0.5f; time < 3.0f; time += 0.1f) {
        a.sample(time, pose_a);
        b.sample(time, pose_b);
        for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
            CHECK(pose_a.local(i) == pose_b.local(i));
            CHECK(pose_a.stiffness()[i] == pose_b.stiffness()[i]);
        }
    }
}

// What every loaded skeleton guarantees, however damaged its bytes were: parents first, unique names, a finite rest
// pose.
void check_skeleton_invariants(const anim::Skeleton& skeleton) {
    std::set<std::string_view> names;
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK((skeleton.is_root(i) || skeleton.parent(i) < i));
        CHECK(names.insert(skeleton.name(i)).second);
        const math::Transform& rest = skeleton.rest_pose()[i];
        for (const float value :
             {rest.translation.x, rest.translation.y, rest.translation.z, rest.rotation.x, rest.rotation.y,
              rest.rotation.z, rest.rotation.w, rest.scale.x, rest.scale.y, rest.scale.z}) {
            CHECK(std::isfinite(value));
        }
    }
}

// What every loaded clip guarantees: it is for the skeleton it was loaded with and lasts a finite, non-negative time.
void check_clip_invariants(const anim::Clip& clip, const anim::Skeleton& skeleton) {
    CHECK(clip.is_for(skeleton));
    CHECK(std::isfinite(clip.duration()));
    CHECK(clip.duration() >= 0.0f);
}

} // namespace

TEST_CASE("Skeletons round trip with the same order, names, hierarchy and rest pose") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Result<anim::Skeleton> loaded = anim::load_skeleton(anim::save(skeleton));
    REQUIRE(loaded.has_value());
    CHECK(loaded->fingerprint() == skeleton.fingerprint());
    REQUIRE(loaded->joint_count() == skeleton.joint_count());
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(loaded->name(i) == skeleton.name(i));
        CHECK(loaded->parent(i) == skeleton.parent(i));
        CHECK(loaded->rest_pose()[i] == skeleton.rest_pose()[i]);
    }
}

TEST_CASE("Clips round trip and sample identically") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip clip = wave_clip(skeleton);
    const anim::Result<anim::Clip> loaded = anim::load_clip(anim::save(clip), skeleton);
    REQUIRE(loaded.has_value());
    CHECK(loaded->name() == "wave");
    CHECK(loaded->duration() == 2.0f);
    CHECK(loaded->key_count() == clip.key_count());
    CHECK(loaded->skeleton_fingerprint() == skeleton.fingerprint());
    check_same_samples(skeleton, clip, *loaded);
}

TEST_CASE("A clip only loads for the skeleton it was saved for") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Skeleton other = bytee::tests::chain(skeleton.joint_count(), {});
    CHECK(other.fingerprint() != skeleton.fingerprint());
    const anim::Result<anim::Clip> loaded = anim::load_clip(anim::save(wave_clip(skeleton)), other);
    REQUIRE_FALSE(loaded.has_value());
    CHECK(loaded.error().message == "clip 'wave' was saved for another skeleton");
    CHECK(loaded.error().code == anim::ErrorCode::InvalidData);
}

TEST_CASE("Wrong, truncated or damaged data is an error, never a crash") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::vector<std::byte> skeleton_bytes = anim::save(skeleton);
    const std::vector<std::byte> clip_bytes = anim::save(wave_clip(skeleton));

    CHECK(anim::load_skeleton(clip_bytes).error().message == "not skeleton data");
    CHECK(anim::load_clip(skeleton_bytes, skeleton).error().message == "not clip data");
    CHECK(anim::load_skeleton({}).error().message == "not skeleton data");
    CHECK(anim::load_skeleton(clip_bytes).error().code == anim::ErrorCode::InvalidData);
    CHECK(anim::load_clip(skeleton_bytes, skeleton).error().code == anim::ErrorCode::InvalidData);

    std::vector<std::byte> future = skeleton_bytes;
    future[4] = std::byte{9};
    CHECK(anim::load_skeleton(future).error().message == "skeleton data has version 9, expected 1 to 3");

    // Every truncation fails cleanly.
    for (std::size_t size = 0; size < skeleton_bytes.size(); ++size) {
        CHECK_FALSE(anim::load_skeleton(std::span{skeleton_bytes}.first(size)).has_value());
    }
    for (std::size_t size = 0; size < clip_bytes.size(); ++size) {
        CHECK_FALSE(anim::load_clip(std::span{clip_bytes}.first(size), skeleton).has_value());
    }
    std::vector<std::byte> longer = clip_bytes;
    longer.push_back(std::byte{0});
    CHECK(anim::load_clip(longer, skeleton).error().message == "corrupt clip data: trailing bytes");

    // Flipping any single byte either still loads (a value changed within its valid range) or fails cleanly; what
    // loads keeps its invariants, and a loaded clip can always be sampled.
    anim::Pose pose{skeleton};
    for (std::size_t i = 0; i < clip_bytes.size(); ++i) {
        std::vector<std::byte> damaged = clip_bytes;
        damaged[i] ^= std::byte{0xFF};
        const anim::Result<anim::Clip> clip = anim::load_clip(damaged, skeleton);
        if (clip) {
            check_clip_invariants(*clip, skeleton);
            clip->sample(0.7f, pose);
        }
    }
    for (std::size_t i = 0; i < skeleton_bytes.size(); ++i) {
        std::vector<std::byte> damaged = skeleton_bytes;
        damaged[i] ^= std::byte{0xFF};
        const anim::Result<anim::Skeleton> loaded = anim::load_skeleton(damaged);
        if (loaded) {
            check_skeleton_invariants(*loaded);
        }
    }
}

TEST_CASE("Files are written and read back") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    // In this build's own directory: presets running at the same time never share the file.
    const std::filesystem::path path = std::filesystem::path{BYTEE_ANIM_TEST_OUTPUT_DIR} / "test_skeleton.bsk";
    REQUIRE(anim::write_file(path, anim::save(skeleton)).has_value());
    const anim::Result<std::vector<std::byte>> bytes = anim::read_file(path);
    REQUIRE(bytes.has_value());
    CHECK(anim::load_skeleton(*bytes)->fingerprint() == skeleton.fingerprint());
    std::filesystem::remove(path);

    const anim::Result<std::vector<std::byte>> missing = anim::read_file(path);
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().code == anim::ErrorCode::Io);

    // A file in a directory that does not exist cannot be written.
    const anim::Result<void> unwritable = anim::write_file(path.parent_path() / "no_such_directory" / "x.bsk", *bytes);
    REQUIRE_FALSE(unwritable.has_value());
    CHECK(unwritable.error().code == anim::ErrorCode::Io);
}

TEST_CASE("Damaged keys are reported like the builder reports them") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    std::vector<std::byte> bytes = anim::save(wave_clip(skeleton));
    // The last 0.2f in the blob is the second stiffness key of right_arm (the stiffness channel comes last).
    const float original = 0.2f;
    const float damaged = 1.5f;
    std::size_t at = bytes.size();
    for (std::size_t i = 0; i + sizeof(float) <= bytes.size(); ++i) {
        if (std::memcmp(bytes.data() + i, &original, sizeof(float)) == 0) {
            at = i;
        }
    }
    REQUIRE(at < bytes.size());
    std::memcpy(bytes.data() + at, &damaged, sizeof(float));
    CHECK(anim::load_clip(bytes, skeleton).error().message ==
          "corrupt clip data: stiffness key 1 of joint 'right_arm' is 1.5, outside [0, 1]");
}
