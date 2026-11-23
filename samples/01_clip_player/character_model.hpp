#pragma once

// A character model loaded from a glTF file: skeleton, clips and skin from bytee::anim_importer, plus the skinned mesh
// of the first skin, read here with cgltf (ByteAnimation does not load meshes; that is the renderer's business). The
// data only: Player animates it with an anim::Character.

#include <bytee/anim/error.hpp>
#include <bytee/anim/gltf.hpp>
#include <bytee/math/vec.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace bytee::samples {

namespace math = bytee::math;

// Matches SkinnedVertex in shaders/scene.glsl (scalar layout, 44 bytes).
struct SkinnedVertex {
    math::Vec3 position;              // mesh space, bind pose
    std::array<uint32_t, 4> joints{}; // skin joint indices
    math::Vec4 weights;               // normalized to sum 1
};
static_assert(sizeof(SkinnedVertex) == 44);

struct CharacterModel {
    std::string name;
    anim::GltfAsset asset;
    std::vector<SkinnedVertex> vertices; // triangle list, indexed
    std::vector<uint32_t> indices;
};

// Loads `path`; the file needs at least one skin with a triangle mesh.
[[nodiscard]] anim::Result<CharacterModel> load_character_model(const std::filesystem::path& path);

} // namespace bytee::samples
