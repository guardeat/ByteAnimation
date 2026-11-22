// Asking for a joint past the last one is a programmer error.

#include <bytee/anim/skeleton.hpp>

int main() {
    bytee::anim::SkeletonBuilder builder;
    builder.add({.name = "root"});
    const bytee::anim::Skeleton skeleton = *builder.build();
    return skeleton.parent(1);
}
