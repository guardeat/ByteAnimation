#include "gltf_channels.hpp"

#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/contacts.hpp>
#include <bytee/anim/gltf.hpp>

#include <cgltf.h>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>

namespace bytee::anim {

namespace {

struct DataDeleter {
    void operator()(cgltf_data* data) const noexcept { cgltf_free(data); }
};
using DataPtr = std::unique_ptr<cgltf_data, DataDeleter>;

[[nodiscard]] std::string_view describe(cgltf_result result) noexcept {
    switch (result) {
    case cgltf_result_success: return "success";
    case cgltf_result_data_too_short: return "data too short";
    case cgltf_result_unknown_format: return "unknown format";
    case cgltf_result_invalid_json: return "invalid JSON";
    case cgltf_result_invalid_gltf: return "invalid glTF";
    case cgltf_result_invalid_options: return "invalid options";
    case cgltf_result_file_not_found: return "file not found";
    case cgltf_result_io_error: return "i/o error";
    case cgltf_result_out_of_memory: return "out of memory";
    case cgltf_result_legacy_gltf: return "glTF 1.0 is not supported";
    case cgltf_result_max_enum: break;
    }
    return "unknown error";
}

[[nodiscard]] ErrorCode code_of(cgltf_result result) noexcept {
    return result == cgltf_result_file_not_found || result == cgltf_result_io_error ? ErrorCode::Io
                                                                                    : ErrorCode::InvalidData;
}

// `error` (same code) with what it happened in put in front: "<kind>'<name>': <message>".
[[nodiscard]] std::unexpected<Error> in_context(std::string_view kind, std::string_view name, const Error& error) {
    return make_error(error.code, "{}'{}': {}", kind, name, error.message);
}

// A glTF matrix: 16 floats, column-major.
[[nodiscard]] math::Mat4 to_mat4(std::span<const float, 16> m) noexcept {
    math::Mat4 matrix;
    for (std::size_t column = 0; column < 4; ++column) {
        matrix.columns[column] = {m[column * 4 + 0], m[column * 4 + 1], m[column * 4 + 2], m[column * 4 + 3]};
    }
    return matrix;
}

[[nodiscard]] math::Transform local_transform(const cgltf_node& node) {
    if (node.has_matrix) {
        return math::to_transform(to_mat4(node.matrix));
    }
    math::Transform transform;
    if (node.has_translation) {
        transform.translation = {node.translation[0], node.translation[1], node.translation[2]};
    }
    if (node.has_rotation) {
        transform.rotation =
            math::normalize(math::Quat{node.rotation[0], node.rotation[1], node.rotation[2], node.rotation[3]});
    }
    if (node.has_scale) {
        transform.scale = {node.scale[0], node.scale[1], node.scale[2]};
    }
    return transform;
}

// Which nodes are joints: skin joints and all their ancestors; every node when there are no skins.
[[nodiscard]] std::vector<bool> select_joint_nodes(const cgltf_data& data) {
    std::vector<bool> selected(data.nodes_count, data.skins_count == 0);
    for (std::size_t s = 0; s < data.skins_count; ++s) {
        const cgltf_skin& skin = data.skins[s];
        for (std::size_t j = 0; j < skin.joints_count; ++j) {
            for (const cgltf_node* node = skin.joints[j]; node != nullptr; node = node->parent) {
                selected[static_cast<std::size_t>(node - data.nodes)] = true;
            }
        }
    }
    return selected;
}

// The joint name of node `index`: its name ("node_<index>" when empty), with "_<index>" appended until it is not in
// `used`; adds it to `used`.
[[nodiscard]] std::string unique_name(const cgltf_node& node, std::size_t index,
                                      std::unordered_set<std::string>& used) {
    const std::string suffix = "_" + std::to_string(index);
    std::string name = node.name != nullptr && node.name[0] != '\0' ? std::string{node.name} : "node" + suffix;
    while (!used.insert(name).second) {
        name += suffix;
    }
    return name;
}

// The joint name of every node; nullopt for nodes outside the skeleton.
[[nodiscard]] std::vector<std::optional<std::string>> name_joints(const cgltf_data& data) {
    const std::vector<bool> selected = select_joint_nodes(data);
    std::vector<std::optional<std::string>> names(data.nodes_count);
    std::unordered_set<std::string> used;
    for (std::size_t i = 0; i < data.nodes_count; ++i) {
        if (selected[i]) {
            names[i] = unique_name(data.nodes[i], i, used);
        }
    }
    return names;
}

class Importer {
private:
    const cgltf_data& data_;
    std::vector<std::optional<std::string>> joint_names_; // per node; nullopt outside the skeleton

public:
    explicit Importer(const cgltf_data& data)
        : data_(data)
        , joint_names_(name_joints(data)) {}

    Result<GltfAsset> run() const {
        Result<Skeleton> skeleton = build_skeleton();
        if (!skeleton) {
            return std::unexpected{std::move(skeleton.error())};
        }
        GltfAsset asset;
        asset.skeleton = *std::move(skeleton);
        for (std::size_t s = 0; s < data_.skins_count; ++s) {
            Result<GltfSkin> skin = import_skin(data_.skins[s], asset.skeleton);
            if (!skin) {
                return std::unexpected{std::move(skin.error())};
            }
            asset.skins.push_back(*std::move(skin));
        }
        for (std::size_t a = 0; a < data_.animations_count; ++a) {
            Result<Clip> clip = import_animation(data_.animations[a], a, asset.skeleton);
            if (!clip) {
                return std::unexpected{std::move(clip.error())};
            }
            asset.clips.push_back(*std::move(clip));
        }
        return asset;
    }

private:
    [[nodiscard]] const std::optional<std::string>& joint_name(const cgltf_node& node) const noexcept {
        return joint_names_[static_cast<std::size_t>(&node - data_.nodes)];
    }

    [[nodiscard]] Result<Skeleton> build_skeleton() const {
        SkeletonBuilder builder;
        for (std::size_t i = 0; i < data_.nodes_count; ++i) {
            if (!joint_names_[i]) {
                continue;
            }
            const cgltf_node& node = data_.nodes[i];
            // Ancestors of skeleton nodes are skeleton nodes, so the glTF parent is the joint parent.
            builder.add({.name = *joint_names_[i],
                         .parent = node.parent != nullptr ? *joint_name(*node.parent) : std::string{},
                         .rest = local_transform(node)});
        }
        return builder.build();
    }

    [[nodiscard]] Result<GltfSkin> import_skin(const cgltf_skin& skin, const Skeleton& skeleton) const {
        GltfSkin result;
        result.name = skin.name != nullptr ? skin.name : "";
        result.joints.reserve(skin.joints_count);
        for (std::size_t j = 0; j < skin.joints_count; ++j) {
            result.joints.push_back(*skeleton.find_joint(*joint_name(*skin.joints[j])));
        }
        result.inverse_bind_matrices.resize(skin.joints_count);
        if (skin.inverse_bind_matrices != nullptr) {
            const std::optional<std::vector<float>> floats =
                detail::read_floats(*skin.inverse_bind_matrices, 16, skin.joints_count);
            if (!floats) {
                return make_error(ErrorCode::InvalidData, "skin '{}' has invalid inverse bind matrices", result.name);
            }
            for (std::size_t j = 0; j < skin.joints_count; ++j) {
                result.inverse_bind_matrices[j] = to_mat4(std::span{*floats}.subspan(j * 16).first<16>());
            }
        }
        return result;
    }

    [[nodiscard]] Result<Clip> import_animation(const cgltf_animation& animation, std::size_t index,
                                                const Skeleton& skeleton) const {
        const std::string name = animation.name != nullptr && animation.name[0] != '\0'
                                     ? std::string{animation.name}
                                     : "animation_" + std::to_string(index);
        ClipBuilder builder{skeleton, name};
        for (std::size_t c = 0; c < animation.channels_count; ++c) {
            const cgltf_animation_channel& channel = animation.channels[c];
            if (channel.target_node == nullptr || !joint_name(*channel.target_node)) {
                continue; // not a joint
            }
            if (!detail::add_channel(builder, channel, *joint_name(*channel.target_node))) {
                return make_error(ErrorCode::InvalidData, "animation '{}' has an unreadable channel {}", name, c);
            }
        }
        Result<Clip> clip = builder.build();
        if (!clip) {
            return in_context("animation ", name, clip.error());
        }
        return clip;
    }
};

// Parses `file`, loads its buffers and validates it.
[[nodiscard]] Result<DataPtr> load(const std::string& file) {
    const cgltf_options options{};
    cgltf_data* raw = nullptr;
    cgltf_result result = cgltf_parse_file(&options, file.c_str(), &raw);
    DataPtr data{raw};
    if (result != cgltf_result_success) {
        return make_error(code_of(result), "cannot load '{}': {}", file, describe(result));
    }
    result = cgltf_load_buffers(&options, data.get(), file.c_str());
    if (result != cgltf_result_success) {
        return make_error(code_of(result), "cannot load the buffers of '{}': {}", file, describe(result));
    }
    result = cgltf_validate(data.get());
    if (result != cgltf_result_success) {
        return make_error(ErrorCode::InvalidData, "'{}' is not valid glTF: {}", file, describe(result));
    }
    return data;
}

} // namespace

Result<GltfAsset> import_gltf(const std::filesystem::path& path, const GltfImportOptions& import_options) {
    const std::string file = path.string();
    const Result<DataPtr> data = load(file);
    if (!data) {
        return std::unexpected{data.error()};
    }
    Result<GltfAsset> asset = Importer{**data}.run();
    if (!asset) {
        return in_context("", file, asset.error());
    }
    if (import_options.detect_contacts) {
        for (Clip& clip : asset->clips) {
            Result<Clip> annotated = annotate_contacts(asset->skeleton, clip);
            if (!annotated) {
                return in_context("", file, annotated.error());
            }
            clip = *std::move(annotated);
        }
    }
    return asset;
}

} // namespace bytee::anim
