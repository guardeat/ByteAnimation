#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/contacts.hpp>
#include <bytee/anim/gltf.hpp>

#include <algorithm>
#include <array>
#include <cgltf.h>
#include <cstddef>
#include <memory>
#include <optional>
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

[[nodiscard]] math::Transform local_transform(const cgltf_node& node) {
    if (node.has_matrix) {
        math::Mat4 matrix;
        for (std::size_t column = 0; column < 4; ++column) {
            matrix.columns[column] = {node.matrix[column * 4 + 0], node.matrix[column * 4 + 1],
                                      node.matrix[column * 4 + 2], node.matrix[column * 4 + 3]};
        }
        return math::to_transform(matrix);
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

// Reads `count` elements of `components` floats from `accessor`, starting at element `first`, every `stride`
// elements (cubic-spline outputs store in-tangent, value, out-tangent: first 1, stride 3).
[[nodiscard]] std::optional<std::vector<float>> read_floats(const cgltf_accessor& accessor, std::size_t components,
                                                            std::size_t count, std::size_t first = 0,
                                                            std::size_t stride = 1) {
    if (cgltf_num_components(accessor.type) != components) {
        return std::nullopt;
    }
    if (count > 0 && first + (count - 1) * stride >= accessor.count) {
        return std::nullopt;
    }
    std::vector<float> values(count * components);
    for (std::size_t i = 0; i < count; ++i) {
        if (!cgltf_accessor_read_float(&accessor, first + i * stride, values.data() + i * components, components)) {
            return std::nullopt;
        }
    }
    return values;
}

class Importer {
private:
    const cgltf_data& data_;
    std::vector<bool> in_skeleton_;
    std::vector<std::string> names_; // per node; empty for nodes outside the skeleton

public:
    explicit Importer(const cgltf_data& data)
        : data_(data)
        , in_skeleton_(data.nodes_count, false)
        , names_(data.nodes_count) {}

    Result<GltfAsset> run() {
        select_nodes();
        name_nodes();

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
    [[nodiscard]] std::size_t index_of(const cgltf_node* node) const noexcept {
        return static_cast<std::size_t>(node - data_.nodes);
    }

    // Skin joints and all their ancestors; every node when there are no skins.
    void select_nodes() {
        if (data_.skins_count == 0) {
            std::ranges::fill(in_skeleton_, true);
            return;
        }
        for (std::size_t s = 0; s < data_.skins_count; ++s) {
            const cgltf_skin& skin = data_.skins[s];
            for (std::size_t j = 0; j < skin.joints_count; ++j) {
                for (const cgltf_node* node = skin.joints[j]; node != nullptr; node = node->parent) {
                    in_skeleton_[index_of(node)] = true;
                }
            }
        }
    }

    void name_nodes() {
        std::unordered_set<std::string> used;
        for (std::size_t i = 0; i < data_.nodes_count; ++i) {
            if (!in_skeleton_[i]) {
                continue;
            }
            const char* const raw = data_.nodes[i].name;
            std::string name = raw != nullptr && raw[0] != '\0' ? std::string{raw} : "node_" + std::to_string(i);
            if (used.contains(name)) {
                name += "_" + std::to_string(i);
            }
            used.insert(name);
            names_[i] = std::move(name);
        }
    }

    [[nodiscard]] Result<Skeleton> build_skeleton() const {
        SkeletonBuilder builder;
        for (std::size_t i = 0; i < data_.nodes_count; ++i) {
            if (!in_skeleton_[i]) {
                continue;
            }
            const cgltf_node& node = data_.nodes[i];
            // Ancestors of skeleton nodes are skeleton nodes, so the glTF parent is the joint parent.
            builder.add({.name = names_[i],
                         .parent = node.parent != nullptr ? names_[index_of(node.parent)] : std::string{},
                         .rest = local_transform(node)});
        }
        return builder.build();
    }

    [[nodiscard]] Result<GltfSkin> import_skin(const cgltf_skin& skin, const Skeleton& skeleton) const {
        GltfSkin result;
        result.name = skin.name != nullptr ? skin.name : "";
        result.joints.reserve(skin.joints_count);
        for (std::size_t j = 0; j < skin.joints_count; ++j) {
            result.joints.push_back(*skeleton.find_joint(names_[index_of(skin.joints[j])]));
        }
        result.inverse_bind_matrices.resize(skin.joints_count);
        if (skin.inverse_bind_matrices != nullptr) {
            const std::optional<std::vector<float>> floats =
                read_floats(*skin.inverse_bind_matrices, 16, skin.joints_count);
            if (!floats) {
                return make_error(ErrorCode::InvalidData, "skin '{}' has invalid inverse bind matrices", result.name);
            }
            for (std::size_t j = 0; j < skin.joints_count; ++j) {
                const float* const m = floats->data() + j * 16;
                for (std::size_t column = 0; column < 4; ++column) {
                    result.inverse_bind_matrices[j].columns[column] = {m[column * 4 + 0], m[column * 4 + 1],
                                                                       m[column * 4 + 2], m[column * 4 + 3]};
                }
            }
        }
        return result;
    }

    // Keys of one channel. Keys at the same time as the previous one replace it (some exporters duplicate keys).
    template <class Value_, std::size_t Components_>
    [[nodiscard]] std::optional<std::vector<Key<Value_>>> read_keys(const cgltf_animation_sampler& sampler) const {
        const std::size_t count = sampler.input->count;
        const bool cubic = sampler.interpolation == cgltf_interpolation_type_cubic_spline;
        const std::optional<std::vector<float>> times = read_floats(*sampler.input, 1, count);
        const std::optional<std::vector<float>> values = cubic ? read_floats(*sampler.output, Components_, count, 1, 3)
                                                               : read_floats(*sampler.output, Components_, count);
        if (!times || !values) {
            return std::nullopt;
        }
        std::vector<Key<Value_>> keys;
        keys.reserve(count);
        for (std::size_t k = 0; k < count; ++k) {
            const float* const v = values->data() + k * Components_;
            Key<Value_> key{.time = (*times)[k]};
            if constexpr (Components_ == 3) {
                key.value = {v[0], v[1], v[2]};
            } else {
                key.value = {v[0], v[1], v[2], v[3]};
            }
            if (!keys.empty() && keys.back().time == key.time) {
                keys.back() = key;
            } else {
                keys.push_back(key);
            }
        }
        return keys;
    }

    [[nodiscard]] Result<Clip> import_animation(const cgltf_animation& animation, std::size_t index,
                                                const Skeleton& skeleton) const {
        std::string name = animation.name != nullptr && animation.name[0] != '\0'
                               ? std::string{animation.name}
                               : "animation_" + std::to_string(index);
        ClipBuilder builder{skeleton, name};
        for (std::size_t c = 0; c < animation.channels_count; ++c) {
            const cgltf_animation_channel& channel = animation.channels[c];
            if (channel.target_node == nullptr || !in_skeleton_[index_of(channel.target_node)] ||
                channel.target_path == cgltf_animation_path_type_weights) {
                continue;
            }
            const cgltf_animation_sampler& sampler = *channel.sampler;
            const Interpolation interpolation =
                sampler.interpolation == cgltf_interpolation_type_step ? Interpolation::Step : Interpolation::Linear;
            const std::string& joint = names_[index_of(channel.target_node)];
            bool valid = true;
            switch (channel.target_path) {
            case cgltf_animation_path_type_translation:
                if (const auto keys = read_keys<math::Vec3, 3>(sampler)) {
                    builder.translation(joint, *keys, interpolation);
                } else {
                    valid = false;
                }
                break;
            case cgltf_animation_path_type_rotation:
                if (const auto keys = read_keys<math::Quat, 4>(sampler)) {
                    builder.rotation(joint, *keys, interpolation);
                } else {
                    valid = false;
                }
                break;
            case cgltf_animation_path_type_scale:
                if (const auto keys = read_keys<math::Vec3, 3>(sampler)) {
                    builder.scale(joint, *keys, interpolation);
                } else {
                    valid = false;
                }
                break;
            default: break;
            }
            if (!valid) {
                return make_error(ErrorCode::InvalidData, "animation '{}' has an unreadable channel {}", name, c);
            }
        }
        Result<Clip> clip = builder.build();
        if (!clip) {
            return make_error(clip.error().code, "animation '{}': {}", name, clip.error().message);
        }
        return clip;
    }
};

} // namespace

Result<GltfAsset> import_gltf(const std::filesystem::path& path, const GltfImportOptions& import_options) {
    const std::string file = path.string();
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
    Result<GltfAsset> asset = Importer{*data}.run();
    if (!asset) {
        return make_error(asset.error().code, "'{}': {}", file, asset.error().message);
    }
    if (import_options.detect_contacts) {
        for (Clip& clip : asset->clips) {
            Result<Clip> annotated = annotate_contacts(asset->skeleton, clip);
            if (!annotated) {
                return make_error(annotated.error().code, "'{}': {}", file, annotated.error().message);
            }
            clip = *std::move(annotated);
        }
    }
    return asset;
}

} // namespace bytee::anim
