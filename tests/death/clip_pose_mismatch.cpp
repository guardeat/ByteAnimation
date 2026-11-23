// Sampling a clip into a pose of another skeleton is a programmer error.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/clip_builder.hpp>

int main() {
    bytee::anim::SkeletonBuilder small;
    small.add({.name = "root"});
    bytee::anim::SkeletonBuilder large;
    large.add({.name = "root"}).add({.name = "child", .parent = "root"});
    const bytee::anim::Skeleton small_skeleton = *small.build();
    const bytee::anim::Skeleton large_skeleton = *large.build();
    const bytee::anim::Clip clip = *bytee::anim::ClipBuilder{large_skeleton, "walk"}.build();
    bytee::anim::Pose pose{small_skeleton};
    clip.sample(0.0f, pose);
    return 0;
}
