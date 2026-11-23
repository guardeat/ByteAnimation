#include "blend_space_weights.hpp"

#include <algorithm>
#include <cstddef>

namespace bytee::anim::detail {

namespace {

// Gradient band interpolation (R. S. Johansen, "Automated Semi-Procedural Animation for Character Locomotion", 2009,
// cartesian variant): sample i's weight is min over j != i of saturate(1 - (p - p_i) . (p_j - p_i) / |p_j - p_i|^2),
// then normalized. A sample alone has weight 1; at p_i only sample i has weight; in 1D it is linear interpolation
// between neighbors, clamped at the ends.
void gradient_band_weights(std::span<const BlendSpace::Sample> samples, math::Vec2 point,
                           std::span<float> weights) noexcept {
    const std::size_t count = samples.size();
    float total = 0.0f;
    for (std::size_t i = 0; i < count; ++i) {
        float weight = 1.0f;
        const math::Vec2 to_point = point - samples[i].position;
        for (std::size_t j = 0; j < count && weight > 0.0f; ++j) {
            if (j == i) {
                continue;
            }
            const math::Vec2 edge = samples[j].position - samples[i].position;
            weight = std::min(weight, math::saturate(1.0f - math::dot(to_point, edge) / math::dot(edge, edge)));
        }
        weights[i] = weight;
        total += weight;
    }
    // Every point gets some weight (the sample nearest along each direction keeps 1 - something > 0), but guard
    // against rounding: fall back to the first sample.
    if (total <= 0.0f) {
        std::fill(weights.begin(), weights.begin() + static_cast<std::ptrdiff_t>(count), 0.0f);
        weights[0] = 1.0f;
        return;
    }
    for (std::size_t i = 0; i < count; ++i) {
        weights[i] /= total;
    }
}

} // namespace

void blend_space_weights(const BlendSpace& space, std::span<const float> params, std::span<float> weights) noexcept {
    const math::Vec2 point{params[space.x.index()], space.y ? params[space.y->index()] : 0.0f};
    gradient_band_weights(space.samples, point, weights);
}

} // namespace bytee::anim::detail
