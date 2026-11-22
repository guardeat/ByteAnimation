// Combining motions of two different builders is a programmer error.

#include <bytee/anim/motion.hpp>

int main() {
    bytee::anim::SkeletonBuilder builder;
    builder.add({.name = "root"});
    const bytee::anim::Skeleton skeleton = *builder.build();
    bytee::anim::MotionBuilder first{skeleton};
    bytee::anim::MotionBuilder second{skeleton};
    const bytee::anim::Motion mixed = blend(first.rest(), second.rest(), 0.5f);
    return mixed.is_valid() ? 0 : 1;
}
