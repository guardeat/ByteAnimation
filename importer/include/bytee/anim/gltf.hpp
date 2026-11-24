#pragma once

// glTF 2.0 import (.gltf with external or embedded buffers, .glb): skeleton, skins and animation clips.
//
//   anim::Result<anim::GltfAsset> asset = anim::import_gltf("CesiumMan.glb");
//   asset->clips[0].sample(time, pose);
//
// The skeleton holds every skin joint plus all of their ancestor nodes (e.g. an "Armature" node above the root
// joint), in glTF's own local-transform terms, so clips apply exactly as authored. Without skins, every node is a
// joint. Morph-target (weights) channels and channels on nodes outside the skeleton are ignored. STEP channels stay
// step; cubic-spline keys keep their values and drop the tangents (sampled linearly).

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/mat.hpp>

#include <filesystem>
#include <string>
#include <vector>

namespace bytee::anim {

struct GltfSkin {
    std::string name;
    // Skeleton joint of each skin joint, in the skin's order (the order mesh JOINTS_0 attributes index).
    std::vector<JointIndex> joints;
    // One per skin joint (identity when the file has none).
    std::vector<math::Mat4> inverse_bind_matrices;
};

struct GltfImportOptions {
    // Find feet and annotate every clip with contacts and sync markers (annotate_contacts, contacts.hpp).
    bool detect_contacts = true;
};

struct GltfAsset {
    Skeleton skeleton;
    std::vector<GltfSkin> skins;
    std::vector<Clip> clips; // one per glTF animation, in file order
};

// Node names become joint names; empty names become "node_<index>", and a name already taken gets "_<index>"
// appended until it is unique ("a", "a_2", "a" at index 2 -> "a", "a_2", "a_2_2"). Unnamed animations become
// "animation_<index>". ErrorCode::Io when the file or its buffers cannot be read,
// ErrorCode::InvalidData for invalid glTF.
[[nodiscard]] Result<GltfAsset> import_gltf(const std::filesystem::path& path, const GltfImportOptions& options = {});

} // namespace bytee::anim
