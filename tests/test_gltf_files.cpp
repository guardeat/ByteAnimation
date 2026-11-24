// gltf.hpp on small generated files (support/gltf_files.hpp): joint names, skeleton selection, animation names and
// the interpolation modes.

#include "support/gltf_files.hpp"
#include "support/joints.hpp"
#include "support/print.hpp"

#include <bytee/anim/gltf.hpp>
#include <bytee/anim/pose.hpp>

#include <doctest/doctest.h>

#include <filesystem>
#include <string_view>
#include <utility>

namespace anim = bytee::anim;
namespace gltf = bytee::tests::gltf;
namespace math = bytee::math;
using bytee::tests::joint;
using math::Quat;
using math::Vec3;

namespace {

anim::GltfAsset import(std::string_view file_name, const gltf::Scene& scene) {
    anim::Result<anim::GltfAsset> asset =
        anim::import_gltf(gltf::write_gltf(file_name, scene), {.detect_contacts = false});
    if (!asset) {
        FAIL(asset.error().message);
    }
    return *std::move(asset);
}

// One root joint "root" animated by `channels` (all targeting node 0).
gltf::Scene animated_root(std::vector<gltf::Channel> channels) {
    return {.nodes = {{.name = "root"}}, .animations = {{.name = "move", .channels = std::move(channels)}}};
}

math::Transform sample(const anim::GltfAsset& asset, float time) {
    anim::Pose pose{asset.skeleton};
    asset.clips.at(0).sample(time, pose, anim::Wrap::Clamp);
    return pose.local(0);
}

} // namespace

TEST_CASE("Duplicate node names get the node index appended until they are unique") {
    // The third "a" (node 2) would become "a_2", which node 1 already has.
    const anim::GltfAsset asset = import("duplicates.gltf", {.nodes = {{.name = "a"}, {.name = "a_2"}, {.name = "a"}}});
    const anim::Skeleton& skeleton = asset.skeleton;
    REQUIRE(skeleton.joint_count() == 3);
    CHECK(skeleton.find_joint("a").has_value());
    CHECK(skeleton.find_joint("a_2").has_value());
    CHECK(skeleton.find_joint("a_2_2").has_value());
}

TEST_CASE("Unnamed nodes become node_<index>, made unique like any other name") {
    const anim::GltfAsset asset =
        import("unnamed.gltf", {.nodes = {{.name = "node_1", .children = {1}}, {.children = {2}}, {.name = ""}}});
    const anim::Skeleton& skeleton = asset.skeleton;
    REQUIRE(skeleton.joint_count() == 3);
    CHECK(skeleton.parent(joint(skeleton, "node_1_1")) == joint(skeleton, "node_1"));
    CHECK(skeleton.parent(joint(skeleton, "node_2")) == joint(skeleton, "node_1_1"));
}

TEST_CASE("Without skins every node is a joint") {
    const anim::GltfAsset asset =
        import("no_skin.gltf", {.nodes = {{.name = "mesh"}, {.name = "hips", .children = {2}}, {.name = "spine"}}});
    const anim::Skeleton& skeleton = asset.skeleton;
    CHECK(skeleton.joint_count() == 3);
    CHECK(skeleton.parent(joint(skeleton, "spine")) == joint(skeleton, "hips"));
    CHECK(asset.skins.empty());
    CHECK(asset.clips.empty());
}

TEST_CASE("With skins, the skeleton is the skin joints and their ancestors; other channels are ignored") {
    const gltf::Scene scene{
        .nodes = {{.name = "armature", .children = {1, 2}}, {.name = "hips"}, {.name = "mesh"}},
        .skin_joints = std::vector<std::size_t>{1},
        .animations = {{.name = "move",
                        .channels = {{.node = 2, .times = {0, 1}, .values = {0, 0, 0, 5, 5, 5}},
                                     {.node = 1, .times = {0, 1}, .values = {0, 0, 0, 1, 0, 0}}}}},
    };
    const anim::GltfAsset asset = import("skinned.gltf", scene);
    const anim::Skeleton& skeleton = asset.skeleton;
    CHECK(skeleton.joint_count() == 2);
    CHECK_FALSE(skeleton.find_joint("mesh").has_value());
    CHECK(skeleton.parent(joint(skeleton, "hips")) == joint(skeleton, "armature"));
    REQUIRE(asset.skins.size() == 1);
    CHECK(asset.skins[0].joints == std::vector<anim::JointIndex>{joint(skeleton, "hips")});
    CHECK(asset.skins[0].inverse_bind_matrices == std::vector<math::Mat4>{math::Mat4{}});

    REQUIRE(asset.clips.size() == 1);
    anim::Pose pose{skeleton};
    asset.clips[0].sample(1.0f, pose, anim::Wrap::Clamp);
    CHECK(pose.translations()[joint(skeleton, "hips")] == Vec3{1, 0, 0});
}

TEST_CASE("Unnamed animations become animation_<index>") {
    const gltf::Channel channel{.times = {0, 1}, .values = {0, 0, 0, 1, 1, 1}};
    const gltf::Scene scene{
        .nodes = {{.name = "root"}},
        .animations = {{.channels = {channel}},
                       {.name = "walk", .channels = {channel}},
                       {.name = "", .channels = {channel}}},
    };
    const anim::GltfAsset asset = import("animation_names.gltf", scene);
    REQUIRE(asset.clips.size() == 3);
    CHECK(asset.clips[0].name() == "animation_0");
    CHECK(asset.clips[1].name() == "walk");
    CHECK(asset.clips[2].name() == "animation_2");
}

TEST_CASE("LINEAR channels: translation, rotation and scale") {
    const Quat quarter = math::from_axis_angle(math::axis::y, math::k_half_pi);
    const anim::GltfAsset asset = import(
        "linear.gltf",
        animated_root(
            {{.path = "translation", .times = {0, 2}, .values = {0, 0, 0, 4, 0, 0}},
             {.path = "rotation", .times = {0, 2}, .values = {0, 0, 0, 1, quarter.x, quarter.y, quarter.z, quarter.w}},
             {.path = "scale", .times = {0, 2}, .values = {1, 1, 1, 3, 3, 3}}}));
    CHECK(asset.clips[0].duration() == doctest::Approx(2.0f));
    const math::Transform middle = sample(asset, 1.0f);
    CHECK(math::approx_equal(middle.translation, Vec3{2, 0, 0}));
    CHECK(math::approx_same_rotation(middle.rotation, math::from_axis_angle(math::axis::y, math::k_half_pi / 2)));
    CHECK(math::approx_equal(middle.scale, Vec3{2, 2, 2}));
}

TEST_CASE("STEP channels hold each key until the next") {
    const anim::GltfAsset asset =
        import("step.gltf", animated_root({{.interpolation = "STEP", .times = {0, 1}, .values = {0, 0, 0, 2, 0, 0}}}));
    CHECK(sample(asset, 0.99f).translation == Vec3{0, 0, 0});
    CHECK(sample(asset, 1.0f).translation == Vec3{2, 0, 0});
}

TEST_CASE("CUBICSPLINE channels keep the values, drop the tangents and sample linearly") {
    // Per key: in-tangent, value, out-tangent. Tangents far from the values show if they leak in.
    const anim::GltfAsset asset =
        import("cubic.gltf", animated_root({{.interpolation = "CUBICSPLINE",
                                             .times = {0, 1},
                                             .values = {9, 9, 9, 0, 0, 0, 9, 9, 9, -9, -9, -9, 2, 0, 0, -9, -9, -9}}}));
    CHECK(sample(asset, 0.0f).translation == Vec3{0, 0, 0});
    CHECK(math::approx_equal(sample(asset, 0.5f).translation, Vec3{1, 0, 0}));
    CHECK(sample(asset, 1.0f).translation == Vec3{2, 0, 0});
}

TEST_CASE("Keys repeating the previous time replace it") {
    const anim::GltfAsset asset =
        import("repeated_keys.gltf",
               animated_root({{.times = {0, 0.5f, 0.5f, 1}, .values = {0, 0, 0, 7, 7, 7, 1, 0, 0, 2, 0, 0}}}));
    CHECK(sample(asset, 0.5f).translation == Vec3{1, 0, 0});
    CHECK(math::approx_equal(sample(asset, 0.25f).translation, Vec3{0.5f, 0, 0}));
}

TEST_CASE("Contact detection runs on small files without feet") {
    const anim::Result<anim::GltfAsset> asset = anim::import_gltf(
        gltf::write_gltf("no_feet.gltf", animated_root({{.times = {0, 1}, .values = {0, 0, 0, 1, 0, 0}}})));
    REQUIRE(asset.has_value());
    CHECK(asset->clips[0].contacts().empty());
}
