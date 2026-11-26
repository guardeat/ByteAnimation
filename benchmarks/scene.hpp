#pragma once

// The data the animation benchmarks share: a crowd of characters on one skeleton, playing the same clips.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>

#include <cstddef>
#include <random>
#include <span>
#include <vector>

namespace bytee::benchmarks {

inline constexpr std::size_t k_joints = 100; // a typical game character

// A random tree of k_joints joints: every joint's parent is one of the few joints before it (skeleton-like depth
// and branching).
[[nodiscard]] anim::Skeleton make_skeleton(std::mt19937& engine);

// A 2 s clip at 30 keys per second: a rotation track on every joint and a translation track on the root (a typical
// character clip).
[[nodiscard]] anim::Clip make_clip(const anim::Skeleton& skeleton, std::mt19937& engine);

// Per joint weights: 1 in the subtree of `joint`, 0 elsewhere (an upper-body mask).
[[nodiscard]] std::vector<float> subtree_weights(const anim::Skeleton& skeleton, anim::JointIndex joint);

// The shared, immutable data and one pose per character (the crowd's output buffers).
struct Scene {
    std::mt19937 engine{12345u};
    anim::Skeleton skeleton;
    anim::Clip clip;
    anim::Clip clip_b;
    anim::Clip clip_c;
    std::size_t characters = 0;
    std::vector<anim::Pose> poses;

    explicit Scene(std::size_t character_count);

    [[nodiscard]] std::size_t joints() const noexcept { return characters * k_joints; }
};

} // namespace bytee::benchmarks
