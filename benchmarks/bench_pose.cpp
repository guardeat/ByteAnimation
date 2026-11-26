// The pose algebra and the inertializer on their own: one call per character, inputs shared, outputs per character.

#include "suites.hpp"

#include <bytee/anim/inertializer.hpp>
#include <bytee/anim/pose.hpp>

#include <cstddef>
#include <span>
#include <string_view>
#include <vector>

namespace bytee::benchmarks {

namespace {

// Two sampled poses to combine and the rest pose (the additive reference).
struct Inputs {
    anim::Pose a;
    anim::Pose b;
    anim::Pose rest;
    std::vector<float> upper_body; // a subtree mask
};

Inputs make_inputs(const Scene& scene) {
    Inputs inputs{.a = anim::Pose{scene.skeleton},
                  .b = anim::Pose{scene.skeleton},
                  .rest = anim::Pose{scene.skeleton},
                  .upper_body = subtree_weights(scene.skeleton, 1)};
    scene.clip.sample(0.3f, inputs.a);
    scene.clip_b.sample(1.1f, inputs.b);
    return inputs;
}

void bench_blend(Harness& harness, Scene& scene, const Inputs& inputs, std::string_view name,
                 std::span<const float> mask) {
    harness.measure(name, scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            anim::blend_poses(inputs.a, inputs.b, 0.25f + static_cast<float>(c % 7) * 0.1f, mask, scene.poses[c]);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

void bench_add(Harness& harness, Scene& scene, const Inputs& inputs, std::string_view name,
               std::span<const float> mask) {
    harness.measure(name, scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            anim::add_pose_delta(inputs.a, inputs.b, inputs.rest, 0.25f + static_cast<float>(c % 7) * 0.1f, mask,
                                 scene.poses[c]);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

// One inertializer per character, mid-transition: two outputs of `a` recorded, then a switch to `b`. Each update
// applies the decaying offset to the character's pose (whatever the previous run left there: the cost does not depend
// on the values).
void bench_inertializer(Harness& harness, Scene& scene, const Inputs& inputs) {
    std::vector<anim::Inertializer> inertializers(scene.characters, anim::Inertializer{scene.skeleton});
    for (std::size_t c = 0; c < scene.characters; ++c) {
        for (int frame = 0; frame < 2; ++frame) {
            scene.poses[c] = inputs.a;
            inertializers[c].update(scene.poses[c], 0.016f);
        }
        scene.poses[c] = inputs.b;
        inertializers[c].transition(scene.poses[c]);
        inertializers[c].update(scene.poses[c], 0.016f);
    }
    harness.measure("Inertializer::update (transition)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            inertializers[c].update(scene.poses[c], 0.016f);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

} // namespace

void run_pose(Harness& harness, Scene& scene) {
    const Inputs inputs = make_inputs(scene);
    bench_blend(harness, scene, inputs, "blend_poses", {});
    bench_blend(harness, scene, inputs, "blend_poses (mask)", inputs.upper_body);
    bench_add(harness, scene, inputs, "add_pose_delta", {});
    bench_add(harness, scene, inputs, "add_pose_delta (mask)", inputs.upper_body);
    bench_inertializer(harness, scene, inputs);
}

} // namespace bytee::benchmarks
