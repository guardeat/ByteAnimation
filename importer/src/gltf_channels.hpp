#pragma once

// Reading glTF accessors and animation channels (private to the importer).

#include <bytee/anim/clip_builder.hpp>

#include <cgltf.h>
#include <cstddef>
#include <optional>
#include <string_view>
#include <vector>

namespace bytee::anim::detail {

// Reads `count` elements of `components` floats from `accessor`, starting at element `first`, every `stride`
// elements (cubic-spline outputs store in-tangent, value, out-tangent: first 1, stride 3). nullopt when the accessor
// has another number of components or too few elements.
[[nodiscard]] std::optional<std::vector<float>> read_floats(const cgltf_accessor& accessor, std::size_t components,
                                                            std::size_t count, std::size_t first = 0,
                                                            std::size_t stride = 1);

// Adds `channel` to `builder` as a track of `joint`; false when its keys cannot be read. Weights (morph target)
// channels are not joint tracks and are skipped. STEP stays step; cubic-spline keys keep their values and drop the
// tangents (linear); keys at the same time as the previous one replace it (some exporters duplicate keys).
[[nodiscard]] bool add_channel(ClipBuilder& builder, const cgltf_animation_channel& channel, std::string_view joint);

} // namespace bytee::anim::detail
