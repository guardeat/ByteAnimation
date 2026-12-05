// Physical characters in one Jolt world: per character and frame, the cost of PhysicalCharacter::update + read_pose
// (the PhysicsBackend's two virtual calls, drive and read, plus the reaction logic around them) and the cost of
// World::step, timed separately within the same frames.

#include "suites.hpp"

#include <bytee/anim/clip_builder.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/physics/world.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <string>
#include <vector>

namespace bytee::benchmarks {

namespace {

constexpr float k_frame = 1.0f / 60.0f; // the world's time step: every step() runs one simulation step

// A humanoid in meters, T-pose facing +Z: hips -> spine -> head; spine -> upper arm -> forearm -> hand; hips -> leg
// -> knee -> foot (15 joints, 13 bodies).
anim::Skeleton make_humanoid() {
    anim::SkeletonBuilder builder;
    builder.add({.name = "hips", .rest = {.translation = {0, 1, 0}}})
        .add({.name = "spine", .parent = "hips", .rest = {.translation = {0, 0.25f, 0}}})
        .add({.name = "head", .parent = "spine", .rest = {.translation = {0, 0.4f, 0}}});
    for (const float side : {1.0f, -1.0f}) {
        const std::string prefix = side > 0.0f ? "left_" : "right_";
        builder.add({.name = prefix + "upper_arm", .parent = "spine", .rest = {.translation = {0.2f * side, 0.3f, 0}}})
            .add({.name = prefix + "forearm",
                  .parent = prefix + "upper_arm",
                  .rest = {.translation = {0.3f * side, 0, 0}}})
            .add({.name = prefix + "hand", .parent = prefix + "forearm", .rest = {.translation = {0.25f * side, 0, 0}}})
            .add({.name = prefix + "leg", .parent = "hips", .rest = {.translation = {0.1f * side, 0, 0}}})
            .add({.name = prefix + "knee", .parent = prefix + "leg", .rest = {.translation = {0, -0.45f, 0}}})
            .add({.name = prefix + "foot", .parent = prefix + "knee", .rest = {.translation = {0, -0.45f, 0}}});
    }
    return *builder.build();
}

// A 1 s loop swaying the spine and swinging the upper arms, so the motors always have work (no body falls asleep).
anim::Clip make_sway(const anim::Skeleton& skeleton) {
    const auto keys = [](math::Vec3 axis, float angle) {
        std::array<anim::RotationKey, 5> result;
        for (std::size_t k = 0; k < result.size(); ++k) {
            const float t = static_cast<float>(k) * 0.25f;
            result[k] = {t, math::from_axis_angle(axis, angle * std::sin(t * math::k_two_pi))};
        }
        return result;
    };
    anim::ClipBuilder builder{skeleton, "sway"};
    builder.rotation("spine", keys(math::axis::z, 0.2f))
        .rotation("left_upper_arm", keys(math::axis::x, 0.6f))
        .rotation("right_upper_arm", keys(math::axis::x, -0.6f));
    return *builder.build();
}

// `count` animated physical characters standing on the ground, 1.5 m apart (they never touch).
struct PhysicsScene {
    anim::Skeleton skeleton = make_humanoid();
    anim::Clip sway = make_sway(skeleton);
    physics::World world = *physics::World::create();
    anim::Pose animated{skeleton};
    std::vector<anim::PhysicalCharacter> characters;
    std::vector<anim::Pose> shown; // per character: the pose to draw

    explicit PhysicsScene(std::size_t count)
        : shown(count, anim::Pose{skeleton}) {
        // The ground: a static floor whose top is at y = 0.
        static_cast<void>(world.create_body({.shape = physics::Box{.half_extents = {2000.0f, 1.0f, 2000.0f}},
                                             .transform = {.translation = {0.0f, -1.0f, 0.0f}},
                                             .motion = physics::MotionType::Static}));
        characters.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            const math::Vec3 at{static_cast<float>(i % 16) * 1.5f, 0.4f, static_cast<float>(i / 16) * 1.5f};
            characters.push_back(*anim::PhysicalCharacter::create(world, skeleton, animated, {.translation = at}));
        }
    }
};

// The time per frame of the characters' update + read_pose and of the world's step, summed over frames.
struct PhaseTimes {
    double characters = 0.0; // nanoseconds
    double step = 0.0;
};

PhaseTimes run_frames(PhysicsScene& scene, std::size_t first_frame, std::size_t frames, float& sum) {
    PhaseTimes times;
    for (std::size_t frame = first_frame; frame < first_frame + frames; ++frame) {
        scene.sway.sample(static_cast<float>(frame) * k_frame, scene.animated);
        times.characters += nanoseconds_of([&] {
            for (anim::PhysicalCharacter& character : scene.characters) {
                character.update(scene.animated, k_frame);
            }
        });
        times.step += nanoseconds_of([&] { scene.world.step(k_frame); });
        times.characters += nanoseconds_of([&] {
            for (std::size_t c = 0; c < scene.characters.size(); ++c) {
                scene.characters[c].read_pose(scene.shown[c]);
            }
        });
        for (const anim::Pose& pose : scene.shown) {
            sum += checksum(pose);
        }
    }
    return times;
}

} // namespace

void run_physics(Harness& harness) {
    PhysicsScene scene{harness.size(256, 8)};
    const std::size_t frames = harness.size(120, 5);
    float sum = 0.0f;
    std::size_t frame = 0;
    run_frames(scene, frame, 10, sum); // warm-up: the characters settle on their motors
    frame += 10;
    PhaseTimes best{std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    for (int run = 0; run < harness.runs(); ++run) {
        const PhaseTimes times = run_frames(scene, frame, frames, sum);
        frame += frames;
        best = {std::min(best.characters, times.characters), std::min(best.step, times.step)};
    }
    harness.keep(sum);
    const double units = static_cast<double>(frames * scene.characters.size());
    Harness::report("PhysicalCharacter update+read_pose", best.characters / units, "character");
    Harness::report(std::format("World::step ({} characters)", scene.characters.size()), best.step / units,
                    "character");
}

} // namespace bytee::benchmarks
