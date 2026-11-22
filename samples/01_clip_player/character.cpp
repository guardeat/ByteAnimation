#include "character.hpp"

#include <cgltf.h>
#include <memory>
#include <utility>

namespace bytee::samples {

namespace {

struct DataDeleter {
    void operator()(cgltf_data* data) const noexcept { cgltf_free(data); }
};

// Appends the triangles of `primitive` (a primitive of a mesh skinned by the first skin).
anim::Result<void> append_primitive(const cgltf_primitive& primitive, Character& character) {
    const cgltf_accessor* positions = nullptr;
    const cgltf_accessor* joints = nullptr;
    const cgltf_accessor* weights = nullptr;
    for (std::size_t a = 0; a < primitive.attributes_count; ++a) {
        const cgltf_attribute& attribute = primitive.attributes[a];
        if (attribute.index != 0) {
            continue;
        }
        switch (attribute.type) {
        case cgltf_attribute_type_position: positions = attribute.data; break;
        case cgltf_attribute_type_joints: joints = attribute.data; break;
        case cgltf_attribute_type_weights: weights = attribute.data; break;
        default: break;
        }
    }
    if (positions == nullptr || joints == nullptr || weights == nullptr) {
        return anim::make_error(anim::ErrorCode::InvalidData, "a skinned primitive lacks POSITION / JOINTS_0 / "
                                                              "WEIGHTS_0");
    }

    const auto base = static_cast<uint32_t>(character.vertices.size());
    for (std::size_t v = 0; v < positions->count; ++v) {
        SkinnedVertex vertex;
        std::array<float, 3> position{};
        std::array<float, 4> weight{};
        std::array<cgltf_uint, 4> joint{};
        if (!cgltf_accessor_read_float(positions, v, position.data(), 3) ||
            !cgltf_accessor_read_uint(joints, v, joint.data(), 4) ||
            !cgltf_accessor_read_float(weights, v, weight.data(), 4)) {
            return anim::make_error(anim::ErrorCode::InvalidData, "unreadable vertex {}", v);
        }
        vertex.position = {position[0], position[1], position[2]};
        const float sum = weight[0] + weight[1] + weight[2] + weight[3];
        const float scale = sum > 0.0f ? 1.0f / sum : 0.0f;
        vertex.weights = {weight[0] * scale, weight[1] * scale, weight[2] * scale, weight[3] * scale};
        vertex.joints = {joint[0], joint[1], joint[2], joint[3]};
        character.vertices.push_back(vertex);
    }
    if (primitive.indices != nullptr) {
        for (std::size_t i = 0; i < primitive.indices->count; ++i) {
            character.indices.push_back(base + static_cast<uint32_t>(cgltf_accessor_read_index(primitive.indices, i)));
        }
    } else {
        for (std::size_t i = 0; i < positions->count; ++i) {
            character.indices.push_back(base + static_cast<uint32_t>(i));
        }
    }
    return {};
}

} // namespace

anim::Result<Character> load_character(const std::filesystem::path& path) {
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

    Character character;
    character.name = path.stem().string();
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
            if (anim::Result<void> appended = append_primitive(primitive, character); !appended) {
                return anim::make_error(appended.error().code, "'{}': {}", file, appended.error().message);
            }
        }
    }
    if (character.indices.empty()) {
        return anim::make_error(anim::ErrorCode::InvalidData, "'{}' has no skinned triangles", file);
    }
    for (const SkinnedVertex& vertex : character.vertices) {
        for (const uint32_t joint : vertex.joints) {
            if (joint >= asset->skins[0].joints.size()) {
                return anim::make_error(anim::ErrorCode::InvalidData, "'{}' has a joint index out of range", file);
            }
        }
    }
    character.asset = *std::move(asset);
    return character;
}

} // namespace bytee::samples
