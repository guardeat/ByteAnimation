#pragma once

// Small skeletons and clips for the death test cases (no doctest here: these programs only abort or return).

#include <bytee/anim/clip.hpp>
#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/skeleton.hpp>

#include <cstddef>
#include <string>

namespace bytee::tests::death {

// A chain prefix_0 -> prefix_1 -> ... of `joints` joints, one unit apart along Y.
inline anim::Skeleton chain_skeleton(std::size_t joints, const std::string& prefix = "joint") {
    anim::SkeletonBuilder builder;
    for (std::size_t i = 0; i < joints; ++i) {
        builder.add({.name = prefix + "_" + std::to_string(i),
                     .parent = i == 0 ? std::string{} : prefix + "_" + std::to_string(i - 1),
                     .rest = {.translation = {0, 1, 0}}});
    }
    return *builder.build();
}

// A clip named `name` for `skeleton` holding its rest pose for one second.
inline anim::Clip rest_clip(const anim::Skeleton& skeleton, const std::string& name) {
    return *anim::ClipBuilder{skeleton, name}.duration(1.0f).build();
}

} // namespace bytee::tests::death
