#include "gltf_channels.hpp"

#include <concepts>
#include <span>

namespace bytee::anim::detail {

std::optional<std::vector<float>> read_floats(const cgltf_accessor& accessor, std::size_t components, std::size_t count,
                                              std::size_t first, std::size_t stride) {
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

namespace {

// The value types of glTF node channels: translation and scale (Vec3), rotation (Quat).
template <class Value_>
concept TrackValue = std::same_as<Value_, math::Vec3> || std::same_as<Value_, math::Quat>;

template <TrackValue Value_>
constexpr std::size_t k_components = std::same_as<Value_, math::Quat> ? 4 : 3;

template <TrackValue Value_>
[[nodiscard]] Value_ to_value(std::span<const float> v) noexcept {
    if constexpr (std::same_as<Value_, math::Quat>) {
        return {v[0], v[1], v[2], v[3]};
    } else {
        return {v[0], v[1], v[2]};
    }
}

// The keys of one sampler; see add_channel for cubic splines and repeated times.
template <TrackValue Value_>
[[nodiscard]] std::optional<std::vector<Key<Value_>>> read_keys(const cgltf_animation_sampler& sampler) {
    constexpr std::size_t components = k_components<Value_>;
    const std::size_t count = sampler.input->count;
    const bool cubic = sampler.interpolation == cgltf_interpolation_type_cubic_spline;
    const std::optional<std::vector<float>> times = read_floats(*sampler.input, 1, count);
    const std::optional<std::vector<float>> values =
        cubic ? read_floats(*sampler.output, components, count, 1, 3) : read_floats(*sampler.output, components, count);
    if (!times || !values) {
        return std::nullopt;
    }
    std::vector<Key<Value_>> keys;
    keys.reserve(count);
    for (std::size_t k = 0; k < count; ++k) {
        const Key<Value_> key{.time = (*times)[k],
                              .value = to_value<Value_>(std::span{*values}.subspan(k * components, components))};
        if (!keys.empty() && keys.back().time == key.time) {
            keys.back() = key;
        } else {
            keys.push_back(key);
        }
    }
    return keys;
}

// ClipBuilder::translation, rotation or scale.
template <TrackValue Value_>
using AddTrack = ClipBuilder& (ClipBuilder::*)(std::string_view, KeySpan<Value_>, Interpolation);

// Adds the track of `sampler` to `joint` through `add`; false when its keys cannot be read.
template <TrackValue Value_>
[[nodiscard]] bool add_track(ClipBuilder& builder, AddTrack<Value_> add, std::string_view joint,
                             const cgltf_animation_sampler& sampler) {
    const std::optional<std::vector<Key<Value_>>> keys = read_keys<Value_>(sampler);
    if (!keys) {
        return false;
    }
    const Interpolation interpolation =
        sampler.interpolation == cgltf_interpolation_type_step ? Interpolation::Step : Interpolation::Linear;
    (builder.*add)(joint, *keys, interpolation);
    return true;
}

} // namespace

bool add_channel(ClipBuilder& builder, const cgltf_animation_channel& channel, std::string_view joint) {
    const cgltf_animation_sampler& sampler = *channel.sampler;
    switch (channel.target_path) {
    case cgltf_animation_path_type_translation:
        return add_track<math::Vec3>(builder, &ClipBuilder::translation, joint, sampler);
    case cgltf_animation_path_type_rotation:
        return add_track<math::Quat>(builder, &ClipBuilder::rotation, joint, sampler);
    case cgltf_animation_path_type_scale: return add_track<math::Vec3>(builder, &ClipBuilder::scale, joint, sampler);
    default: return true;
    }
}

} // namespace bytee::anim::detail
