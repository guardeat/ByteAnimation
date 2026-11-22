// Evaluating a pose with another skeleton's joint count is a programmer error.

#include <bytee/anim/pose.hpp>

#include <vector>

int main() {
    bytee::anim::SkeletonBuilder small;
    small.add({.name = "root"});
    bytee::anim::SkeletonBuilder large;
    large.add({.name = "root"}).add({.name = "child", .parent = "root"});
    const bytee::anim::Skeleton small_skeleton = *small.build();
    const bytee::anim::Skeleton large_skeleton = *large.build();
    const bytee::anim::Pose pose{small_skeleton};
    std::vector<bytee::math::Transform> model(large_skeleton.joint_count());
    bytee::anim::to_model(large_skeleton, pose, model);
    return 0;
}
