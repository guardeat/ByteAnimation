// Blend spaces, property tests: on random layouts and parameter values the weights are a partition of unity
// (non-negative, summing to 1), and a sample's motion plays alone at its position.

#include "support/random.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <utility>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::Random;

namespace {

constexpr int k_layouts = 50;
constexpr int k_points = 200;
// A sum of up to k_max_blend_samples weights, each rounded once.
constexpr float k_sum_tolerance = 1e-5f;

anim::Program compile(const anim::MotionBuilder& builder, anim::Motion output) {
    anim::Result<anim::Program> program = builder.compile(output);
    REQUIRE_MESSAGE(program.has_value(), program.error().message);
    return *std::move(program);
}

// The weights of blend space 0 for the state's current parameters: one per sample, checked to be a partition of unity.
std::vector<float> checked_weights(const anim::ProgramState& state, std::size_t samples) {
    std::array<float, anim::k_max_blend_samples> buffer{};
    state.blend_space_weights(0, buffer);
    const std::vector<float> weights(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(samples));
    float total = 0.0f;
    for (const float weight : weights) {
        CHECK(weight >= 0.0f);
        total += weight;
    }
    CHECK(math::approx_equal(total, 1.0f, k_sum_tolerance));
    return weights;
}

float separation(float a, float b) {
    return math::abs(a - b);
}
float separation(math::Vec2 a, math::Vec2 b) {
    return math::length(a - b);
}

// Positions that are at least `spacing` apart (blend spaces need distinct positions; near-duplicates are legal but
// make "alone at its position" a matter of rounding).
template <class Position_, class Make_>
std::vector<Position_> spread_positions(std::size_t count, float spacing, Make_ make) {
    std::vector<Position_> positions;
    while (positions.size() < count) {
        const Position_ candidate = make();
        const bool far = std::ranges::all_of(
            positions, [&](const Position_& other) { return separation(other, candidate) >= spacing; });
        if (far) {
            positions.push_back(candidate);
        }
    }
    return positions;
}

} // namespace

TEST_CASE("1D blend space weights are a partition of unity for any parameter value, exact at sample positions") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{301u};
    for (int layout = 0; layout < k_layouts; ++layout) {
        const auto count = static_cast<std::size_t>(random.uniform(2.0f, 9.0f));
        const std::vector<float> positions =
            spread_positions<float>(count, 0.05f, [&] { return random.uniform(-5.0f, 5.0f); });
        anim::MotionBuilder m{skeleton};
        const auto speed = m.param("speed");
        std::vector<anim::BlendSample> samples;
        for (const float position : positions) {
            samples.push_back({position, m.rest()});
        }
        const anim::Program program = compile(m, m.blend_space(speed, samples));
        anim::ProgramState state{program};

        for (std::size_t i = 0; i < count; ++i) {
            state.set(speed, positions[i]);
            const std::vector<float> weights = checked_weights(state, count);
            for (std::size_t j = 0; j < count; ++j) {
                CHECK(weights[j] == doctest::Approx(i == j ? 1.0f : 0.0f));
            }
        }
        // Outside the samples too: the nearest end plays alone.
        for (int point = 0; point < k_points; ++point) {
            state.set(speed, random.uniform(-8.0f, 8.0f));
            static_cast<void>(checked_weights(state, count));
        }
    }
}

TEST_CASE("2D blend space weights are a partition of unity for any point, exact at sample positions") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    Random random{302u};
    for (int layout = 0; layout < k_layouts; ++layout) {
        const auto count = static_cast<std::size_t>(random.uniform(2.0f, 12.0f));
        const std::vector<math::Vec2> positions =
            spread_positions<math::Vec2>(count, 0.1f, [&] { return random.vec2(3.0f); });
        anim::MotionBuilder m{skeleton};
        const auto x = m.param("x");
        const auto y = m.param("y");
        std::vector<anim::BlendSample2D> samples;
        for (const math::Vec2 position : positions) {
            samples.push_back({position, m.rest()});
        }
        const anim::Program program = compile(m, m.blend_space(x, y, samples));
        anim::ProgramState state{program};

        for (std::size_t i = 0; i < count; ++i) {
            state.set(x, positions[i].x);
            state.set(y, positions[i].y);
            const std::vector<float> weights = checked_weights(state, count);
            for (std::size_t j = 0; j < count; ++j) {
                CHECK(weights[j] == doctest::Approx(i == j ? 1.0f : 0.0f));
            }
        }
        for (int point = 0; point < k_points; ++point) {
            const math::Vec2 at = random.vec2(5.0f);
            state.set(x, at.x);
            state.set(y, at.y);
            static_cast<void>(checked_weights(state, count));
        }
    }
}
