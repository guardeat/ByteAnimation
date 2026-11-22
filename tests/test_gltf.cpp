// gltf.hpp: importing skeletons, skins and clips from the Khronos glTF sample models (downloaded at configure time,
// see tests/CMakeLists.txt; licenses in docs/architecture.md §13).

#include "support/print.hpp"

#include <bytee/anim/archive.hpp>
#include <bytee/anim/gltf.hpp>
#include <bytee/anim/pose.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
#include <string_view>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using math::Quat;
using math::Vec3;

namespace {

anim::GltfAsset load(const char* model) {
    anim::Result<anim::GltfAsset> asset =
        anim::import_gltf(std::filesystem::path{BYTEE_ANIM_TEST_ASSETS} / (std::string{model} + ".glb"));
    if (!asset) {
        FAIL(asset.error().message);
    }
    return *std::move(asset);
}

anim::JointIndex joint(const anim::Skeleton& skeleton, const char* name) {
    const std::optional<anim::JointIndex> index = skeleton.find_joint(name);
    REQUIRE(index.has_value());
    return *index;
}

} // namespace

TEST_CASE("CesiumMan: skin joints plus their ancestor nodes, one clip") {
    const anim::GltfAsset asset = load("CesiumMan");
    const anim::Skeleton& skeleton = asset.skeleton;
    // 19 skin joints + "Armature" + "Z_UP".
    CHECK(skeleton.joint_count() == 21);
    CHECK(skeleton.name(0) == "Z_UP");
    CHECK(skeleton.name(1) == "Armature");
    CHECK(skeleton.parent(joint(skeleton, "Skeleton_torso_joint_1")) == joint(skeleton, "Armature"));

    // Matrix nodes are decomposed: Z_UP rotates +Y to -Z... its matrix maps (0, 1, 0) to (0, 0, -1).
    const math::Transform z_up = skeleton.rest_pose()[0];
    CHECK(math::approx_equal(math::transform_vector(z_up, math::axis::y), Vec3{0, 0, -1}));

    REQUIRE(asset.skins.size() == 1);
    const anim::GltfSkin& skin = asset.skins[0];
    CHECK(skin.joints.size() == 19);
    CHECK(skin.inverse_bind_matrices.size() == 19);
    CHECK(skeleton.name(skin.joints[0]) == "Skeleton_torso_joint_1");
    CHECK(math::approx_equal(skin.inverse_bind_matrices[0].columns[3],
                             math::Vec4{0.05130045861005783f, -0.0049998159520328045f, -0.6770592331886292f, 1.0f}));

    REQUIRE(asset.clips.size() == 1);
    const anim::Clip& clip = asset.clips[0];
    CHECK(clip.name() == "animation_0");
    CHECK(clip.duration() == doctest::Approx(2.0f));
    CHECK(clip.skeleton_fingerprint() == skeleton.fingerprint());

    // The bind pose: the rest pose's model matrices times the inverse bind matrices give (nearly) identity.
    anim::Pose pose{skeleton};
    std::vector<math::Mat4> model(skeleton.joint_count());
    anim::to_model_matrices(skeleton, pose, model);
    const math::Mat4 root_inverse = math::inverse(model[joint(skeleton, "Armature")]);
    for (std::size_t j = 0; j < skin.joints.size(); ++j) {
        // Inverse bind matrices are relative to the skinned mesh (here: under Armature's parent chain).
        CHECK(math::approx_equal(root_inverse * model[skin.joints[j]] * skin.inverse_bind_matrices[j], math::Mat4{},
                                 1e-3f));
    }
}

TEST_CASE("Fox: three named clips with the authored keys") {
    const anim::GltfAsset asset = load("Fox");
    const anim::Skeleton& skeleton = asset.skeleton;
    CHECK(skeleton.joint_count() == 25); // 24 skin joints + "root"
    REQUIRE(asset.clips.size() == 3);
    CHECK(asset.clips[0].name() == "Survey");
    CHECK(asset.clips[1].name() == "Walk");
    CHECK(asset.clips[2].name() == "Run");
    CHECK(asset.clips[0].duration() == doctest::Approx(3.4166667f));
    CHECK(asset.clips[1].duration() == doctest::Approx(0.7083333f));
    CHECK(asset.clips[2].duration() == doctest::Approx(1.1583333f));

    // Walk, b_Hip_01: the second key (t = 1/24 s), and halfway between the first two.
    const anim::Clip& walk = asset.clips[1];
    const anim::JointIndex hip = joint(skeleton, "b_Hip_01");
    anim::Pose pose{skeleton};
    walk.sample(0.0416666679f, pose, anim::Wrap::Clamp);
    CHECK(math::approx_equal(pose.translations()[hip], Vec3{0.6509571671f, 24.5516338348f, 40.1925582885f}));
    CHECK(math::approx_same_rotation(pose.rotations()[hip],
                                     Quat{0.1303456723f, -0.7099418640f, -0.1249790638f, 0.6807149052f}));
    walk.sample(0.0208333340f, pose, anim::Wrap::Clamp);
    CHECK(math::approx_equal(pose.translations()[hip],
                             math::lerp(Vec3{0.2231982201f, 24.5516338348f, 40.0513114929f},
                                        Vec3{0.6509571671f, 24.5516338348f, 40.1925582885f}, 0.5f),
                             1e-4f));
    // Joints without channels hold the node's rest transform.
    const anim::JointIndex root = joint(skeleton, "root");
    CHECK(pose.local(root) == skeleton.rest_pose()[root]);
    CHECK(pose.stiffness()[hip] == anim::k_default_stiffness);
}

TEST_CASE("RiggedSimple and RiggedFigure import and survive the runtime format") {
    for (const char* model : {"RiggedSimple", "RiggedFigure"}) {
        CAPTURE(model);
        const anim::GltfAsset asset = load(model);
        REQUIRE(asset.clips.size() == 1);
        const anim::Result<anim::Skeleton> skeleton = anim::load_skeleton(anim::save(asset.skeleton));
        REQUIRE(skeleton.has_value());
        CHECK(skeleton->fingerprint() == asset.skeleton.fingerprint());
        const anim::Result<anim::Clip> clip = anim::load_clip(anim::save(asset.clips[0]), *skeleton);
        REQUIRE(clip.has_value());
        anim::Pose original{asset.skeleton};
        anim::Pose loaded{*skeleton};
        for (float time = 0.0f; time < asset.clips[0].duration(); time += 0.05f) {
            asset.clips[0].sample(time, original);
            clip->sample(time, loaded);
            for (anim::JointIndex i = 0; i < skeleton->joint_count(); ++i) {
                CHECK(original.local(i) == loaded.local(i));
            }
        }
    }
}

TEST_CASE("Missing files are an i/o error") {
    const anim::Result<anim::GltfAsset> asset = anim::import_gltf("does/not/exist.glb");
    REQUIRE_FALSE(asset.has_value());
    CHECK(asset.error().code == anim::ErrorCode::Io);
    CHECK(asset.error().message == "cannot load 'does/not/exist.glb': file not found");
}

TEST_CASE("The importer finds feet and annotates contacts and sync markers") {
    const anim::GltfAsset fox = load("Fox");
    const anim::Clip& walk = fox.clips[1];
    std::vector<std::string_view> feet;
    for (const anim::Contact& contact : walk.contacts()) {
        if (std::ranges::find(feet, fox.skeleton.name(contact.joint)) == feet.end()) {
            feet.push_back(fox.skeleton.name(contact.joint));
        }
    }
    // All four legs: the front legs end at the wrist ("hand"), the back legs at the foot.
    CHECK(feet.size() == 4);
    CHECK(std::ranges::find(feet, "b_LeftHand_011") != feet.end());
    CHECK(std::ranges::find(feet, "b_RightFoot02_022") != feet.end());
    CHECK(walk.sync_markers().size() == 1);
    CHECK(fox.clips[2].sync_markers().size() == 1); // Run: the same foot lands once per cycle

    const anim::GltfAsset cesium = load("CesiumMan");
    CHECK(cesium.clips[0].contacts().size() >= 2);
    CHECK_FALSE(cesium.clips[0].sync_markers().empty());

    const anim::Result<anim::GltfAsset> plain =
        anim::import_gltf(std::filesystem::path{BYTEE_ANIM_TEST_ASSETS} / "Fox.glb", {.detect_contacts = false});
    REQUIRE(plain.has_value());
    CHECK(plain->clips[1].contacts().empty());
}
