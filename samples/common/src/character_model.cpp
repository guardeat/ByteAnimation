#include <bytee/samples/character_model.hpp>

#include <array>
#include <cgltf.h>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>

namespace bytee::samples {

namespace {

struct DataDeleter {
    void operator()(cgltf_data* data) const noexcept { cgltf_free(data); }
};

// What a skinned primitive's vertices are made of; `normals` may be missing.
struct Attributes {
    const cgltf_accessor* positions = nullptr;
    const cgltf_accessor* normals = nullptr;
    const cgltf_accessor* joints = nullptr;
    const cgltf_accessor* weights = nullptr;
};

Attributes find_attributes(const cgltf_primitive& primitive) noexcept {
    Attributes found;
    for (const cgltf_attribute& attribute : std::span{primitive.attributes, primitive.attributes_count}) {
        if (attribute.index != 0) {
            continue;
        }
        switch (attribute.type) {
        case cgltf_attribute_type_position: found.positions = attribute.data; break;
        case cgltf_attribute_type_normal: found.normals = attribute.data; break;
        case cgltf_attribute_type_joints: found.joints = attribute.data; break;
        case cgltf_attribute_type_weights: found.weights = attribute.data; break;
        default: break;
        }
    }
    return found;
}

anim::Result<render::MeshData> read_primitive(const cgltf_primitive& primitive, const Attributes& attributes,
                                              std::size_t joint_count) {
    render::MeshData mesh;
    for (std::size_t v = 0; v < attributes.positions->count; ++v) {
        std::array<float, 3> position{};
        std::array<float, 3> normal{0.0f, 1.0f, 0.0f};
        std::array<cgltf_uint, 4> joints{};
        render::SkinVertex skin;
        if (!cgltf_accessor_read_float(attributes.positions, v, position.data(), 3) ||
            (attributes.normals != nullptr && !cgltf_accessor_read_float(attributes.normals, v, normal.data(), 3)) ||
            !cgltf_accessor_read_uint(attributes.joints, v, joints.data(), 4) ||
            !cgltf_accessor_read_float(attributes.weights, v, skin.weights.data(), 4)) {
            return anim::make_error(anim::ErrorCode::InvalidData, "unreadable vertex {}", v);
        }
        for (std::size_t i = 0; i < joints.size(); ++i) {
            if (joints[i] >= joint_count) {
                return anim::make_error(anim::ErrorCode::InvalidData, "vertex {} has a joint index out of range", v);
            }
            skin.joints[i] = static_cast<std::uint16_t>(joints[i]);
        }
        mesh.vertices.push_back({.position = {position[0], position[1], position[2]},
                                 .normal = math::normalize(math::Vec3{normal[0], normal[1], normal[2]})});
        mesh.skin.push_back(skin);
    }
    const std::size_t index_count = primitive.indices != nullptr ? primitive.indices->count : mesh.vertices.size();
    for (std::size_t i = 0; i < index_count; ++i) {
        mesh.indices.push_back(static_cast<std::uint32_t>(
            primitive.indices != nullptr ? cgltf_accessor_read_index(primitive.indices, i) : i));
    }
    return mesh;
}

// Each triangle gets vertices of its own with the triangle's normal: how glTF wants meshes without normals shown (the
// Fox is one).
render::MeshData with_flat_normals(const render::MeshData& mesh) {
    render::MeshData flat;
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const std::span<const std::uint32_t, 3> corners{&mesh.indices[i], 3};
        const math::Vec3 a = mesh.vertices[corners[0]].position;
        const math::Vec3 across =
            math::cross(mesh.vertices[corners[1]].position - a, mesh.vertices[corners[2]].position - a);
        if (math::length(across) <= 0.0f) {
            continue; // nothing to see
        }
        for (const std::uint32_t corner : corners) {
            flat.indices.push_back(static_cast<std::uint32_t>(flat.vertices.size()));
            flat.vertices.push_back({.position = mesh.vertices[corner].position, .normal = math::normalize(across)});
            flat.skin.push_back(mesh.skin[corner]);
        }
    }
    return flat;
}

// Appends the triangles of `primitive` (a primitive of a mesh skinned by the first skin, which has `joint_count`).
anim::Result<void> append_primitive(const cgltf_primitive& primitive, std::size_t joint_count, render::MeshData& mesh) {
    const Attributes attributes = find_attributes(primitive);
    if (attributes.positions == nullptr || attributes.joints == nullptr || attributes.weights == nullptr) {
        return anim::make_error(anim::ErrorCode::InvalidData, "a skinned primitive lacks POSITION / JOINTS_0 / "
                                                              "WEIGHTS_0");
    }
    anim::Result<render::MeshData> read = read_primitive(primitive, attributes, joint_count);
    if (!read) {
        return std::unexpected{std::move(read).error()};
    }
    const render::MeshData part = attributes.normals != nullptr ? *std::move(read) : with_flat_normals(*read);
    const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.insert(mesh.vertices.end(), part.vertices.begin(), part.vertices.end());
    mesh.skin.insert(mesh.skin.end(), part.skin.begin(), part.skin.end());
    for (const std::uint32_t index : part.indices) {
        mesh.indices.push_back(base + index);
    }
    return {};
}

} // namespace

anim::Result<CharacterModel> load_character_model(const std::filesystem::path& path) {
    anim::Result<anim::GltfAsset> asset = anim::import_gltf(path);
    if (!asset) {
        return std::unexpected{std::move(asset.error())};
    }
    if (asset->skins.empty()) {
        return anim::make_error(anim::ErrorCode::InvalidData, "'{}' has no skin", path.string());
    }

    // The importer validated the file; read it again for the mesh.
    const std::string file = path.string();
    const cgltf_options options{};
    cgltf_data* raw = nullptr;
    if (cgltf_parse_file(&options, file.c_str(), &raw) != cgltf_result_success) {
        return anim::make_error(anim::ErrorCode::Io, "cannot read '{}'", file);
    }
    const std::unique_ptr<cgltf_data, DataDeleter> data{raw};
    if (cgltf_load_buffers(&options, data.get(), file.c_str()) != cgltf_result_success) {
        return anim::make_error(anim::ErrorCode::Io, "cannot read the buffers of '{}'", file);
    }

    CharacterModel model;
    model.name = path.stem().string();
    for (std::size_t n = 0; n < data->nodes_count; ++n) {
        const cgltf_node& node = data->nodes[n];
        if (node.mesh == nullptr || node.skin != &data->skins[0]) {
            continue;
        }
        for (std::size_t p = 0; p < node.mesh->primitives_count; ++p) {
            const cgltf_primitive& primitive = node.mesh->primitives[p];
            if (primitive.type != cgltf_primitive_type_triangles) {
                continue;
            }
            if (anim::Result<void> appended = append_primitive(primitive, asset->skins[0].joints.size(), model.mesh);
                !appended) {
                return anim::make_error(appended.error().code, "'{}': {}", file, appended.error().message);
            }
        }
    }
    if (model.mesh.indices.empty()) {
        return anim::make_error(anim::ErrorCode::InvalidData, "'{}' has no skinned triangles", file);
    }
    model.asset = *std::move(asset);
    return model;
}

} // namespace bytee::samples
