#include "scene.hpp"

#include <bytee/anim/clip_builder.hpp>

#include <algorithm>
#include <cstddef>
#include <string>

namespace bytee::benchmarks {

anim::Skeleton make_skeleton(std::mt19937& engine) {
    std::uniform_real_distribution<float> uniform{-1.0f, 1.0f};
    anim::SkeletonBuilder builder;
    for (std::size_t i = 0; i < k_joints; ++i) {
        const std::size_t parent = i == 0 ? 0 : i - 1 - std::min<std::size_t>(i - 1, engine() % 4);
        builder.add({.name = "joint_" + std::to_string(i),
                     .parent = i == 0 ? std::string{} : "joint_" + std::to_string(parent),
                     .rest = {.translation = {uniform(engine), uniform(engine), uniform(engine)},
                              .rotation = math::normalize(
                                  math::Quat{uniform(engine), uniform(engine), uniform(engine), 2.0f})}});
    }
    return *builder.build();
}

anim::Clip make_clip(const anim::Skeleton& skeleton, std::mt19937& engine) {
    std::uniform_real_distribution<float> uniform{-1.0f, 1.0f};
    constexpr std::size_t k_keys = 61;
    anim::ClipBuilder builder{skeleton, "benchmark"};
    std::vector<anim::RotationKey> rotations(k_keys);
    for (std::size_t joint = 0; joint < skeleton.joint_count(); ++joint) {
        for (std::size_t k = 0; k < k_keys; ++k) {
            rotations[k] = {static_cast<float>(k) / 30.0f,
                            math::normalize(math::Quat{uniform(engine), uniform(engine), uniform(engine), 2.0f})};
        }
        builder.rotation(skeleton.name(static_cast<anim::JointIndex>(joint)), rotations);
    }
    std::vector<anim::TranslationKey> translations(k_keys);
    for (std::size_t k = 0; k < k_keys; ++k) {
        translations[k] = {static_cast<float>(k) / 30.0f, {uniform(engine), uniform(engine), uniform(engine)}};
    }
    builder.translation(skeleton.name(0), translations);
    return *builder.build();
}

std::vector<float> subtree_weights(const anim::Skeleton& skeleton, anim::JointIndex joint) {
    std::vector<float> weights(skeleton.joint_count(), 0.0f);
    std::fill(weights.begin() + static_cast<std::ptrdiff_t>(joint),
              weights.begin() + static_cast<std::ptrdiff_t>(skeleton.subtree_end(joint)), 1.0f);
    return weights;
}

// The skeleton and clips come from one random sequence, in a fixed order, so every run measures the same data.
Scene::Scene(std::size_t character_count)
    : skeleton(make_skeleton(engine))
    , clip(make_clip(skeleton, engine))
    , clip_b(make_clip(skeleton, engine))
    , clip_c(make_clip(skeleton, engine))
    , characters(character_count)
    , poses(character_count, anim::Pose{skeleton}) {}

} // namespace bytee::benchmarks
