#pragma once

// A character model loaded from a glTF file: skeleton, clips and skin from bytee::anim_importer, plus the skinned mesh
// of the first skin, read here with cgltf (ByteAnimation does not load meshes; that is the renderer's business). The
// data only: Player animates it with an anim::Character.

#include <bytee/anim/error.hpp>
#include <bytee/anim/gltf.hpp>
#include <bytee/render/mesh.hpp>

#include <filesystem>
#include <string>

namespace bytee::samples {

namespace math = bytee::math;

struct CharacterModel {
    std::string name;
    anim::GltfAsset asset;
    render::MeshData mesh; // with a skin: its joints are the asset's first skin's
};

// Loads `path`; the file needs at least one skin with a triangle mesh.
[[nodiscard]] anim::Result<CharacterModel> load_character_model(const std::filesystem::path& path);

} // namespace bytee::samples
