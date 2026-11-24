// ByteAnimation micro-benchmarks: per-joint cost of the per-frame work, for a crowd sharing one skeleton.
//   bytee_anim_benchmarks [--quick]   (--quick: 1k characters instead of 10k, for automated runs)
// Build with the release preset for meaningful numbers. Each benchmark runs 5 times; the best run is printed.

#include <bytee/anim/anim.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;

namespace {

// Keeps results observable so the optimizer cannot drop the measured work.
volatile float g_sink = 0.0f;

constexpr std::size_t k_joints = 100; // a typical game character

template <class Function_>
void measure(std::string_view name, std::size_t joints, Function_&& function) {
    double best = std::numeric_limits<double>::max();
    for (int run = 0; run < 5; ++run) {
        const auto start = std::chrono::steady_clock::now();
        function();
        const std::chrono::duration<double, std::nano> elapsed = std::chrono::steady_clock::now() - start;
        best = std::min(best, elapsed.count());
    }
    std::printf("%-34.*s %8.2f ns/joint\n", static_cast<int>(name.size()), name.data(),
                best / static_cast<double>(joints));
}

// A random tree: every joint's parent is one of the few joints before it (skeleton-like depth and branching).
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

// A 2 s clip at 30 keys per second: a rotation track on every joint and a translation track on the root (a typical
// character clip).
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

} // namespace

int main(int argc, char** argv) {
    const bool quick = argc > 1 && std::string_view{argv[1]} == "--quick";
    const std::size_t characters = quick ? 1'000 : 10'000;
    std::printf("ByteAnimation benchmarks, %zu characters x %zu joints\n", characters, k_joints);

    std::mt19937 engine{12345u};
    const anim::Skeleton skeleton = make_skeleton(engine);
    std::vector<anim::Pose> poses(characters, anim::Pose{skeleton});
    std::vector<math::Transform> model(characters * k_joints);
    std::vector<math::Mat4> matrices(characters * k_joints);
    const std::size_t joints = characters * k_joints;

    const anim::Clip clip = make_clip(skeleton, engine);
    measure("Clip::sample (all channels)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            clip.sample(static_cast<float>(c) * 0.0137f, poses[c]); // characters at different times
        }
    });
    // A typical locomotion program: walk / run blend, an upper-body layer and an additive lean.
    const anim::Clip clip_b = make_clip(skeleton, engine);
    const anim::Clip clip_c = make_clip(skeleton, engine);
    anim::MotionBuilder m{skeleton};
    const anim::ParamId speed = m.param("speed", 0.4f);
    const anim::Motion move = blend(m.clip(clip), m.clip(clip_b), speed);
    const anim::Motion layered = blend(move, m.clip(clip_c), 0.7f, m.subtree_mask(skeleton.name(1)));
    const anim::Program program = *m.compile(additive(layered, m.clip(clip_b, {.speed = 0.5f}), 0.3f));
    std::vector<anim::ProgramState> states(characters, anim::ProgramState{program});
    measure("ProgramState::evaluate (5 nodes)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            states[c].update(0.016f + static_cast<float>(c) * 1e-6f);
            states[c].evaluate(poses[c]);
        }
    });
    // A 2D locomotion blend space: idle in the middle, four directions at speed 1 and 3 (9 samples).
    anim::MotionBuilder space_builder{skeleton};
    const anim::ParamId x = space_builder.param("x", 0.7f);
    const anim::ParamId y = space_builder.param("y", 1.9f);
    std::vector<anim::BlendSample2D> samples{{{0.0f, 0.0f}, space_builder.clip(clip)}};
    for (const float radius : {1.0f, 3.0f}) {
        for (const math::Vec2 direction : {math::Vec2{1, 0}, math::Vec2{-1, 0}, math::Vec2{0, 1}, math::Vec2{0, -1}}) {
            samples.push_back({direction * radius, space_builder.clip(samples.size() % 2 == 0 ? clip_b : clip_c)});
        }
    }
    const anim::Program space_program = *space_builder.compile(space_builder.blend_space(x, y, samples));
    std::vector<anim::ProgramState> space_states(characters, anim::ProgramState{space_program});
    measure("blend space 2D (9 samples)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            space_states[c].update(0.016f);
            space_states[c].evaluate(poses[c]);
        }
    });
    // The full per-character frame: program, fade, root motion and events.
    std::vector<std::unique_ptr<anim::Character>> characters_list;
    characters_list.reserve(characters);
    for (std::size_t c = 0; c < characters; ++c) {
        characters_list.push_back(
            std::make_unique<anim::Character>(skeleton, anim::CharacterOptions{.root_motion_joint = "joint_0"}));
        static_cast<void>(characters_list.back()->play(program));
    }
    measure("Character::update (program above)", joints, [&] {
        for (const std::unique_ptr<anim::Character>& character : characters_list) {
            character->update(0.016f);
        }
    });
    // IK after the animation: a look-at and two two-bone goals (hands / feet), solved per character.
    std::vector<std::unique_ptr<anim::Goals>> goal_sets;
    goal_sets.reserve(characters);
    for (std::size_t c = 0; c < characters; ++c) {
        auto goals = std::make_unique<anim::Goals>(skeleton);
        anim::LookAtGoal look = *anim::look_at_goal(skeleton, "joint_10");
        look.target.target = math::Vec3{1.0f, 2.0f, 3.0f};
        goals->add(look);
        for (const char* end : {"joint_70", "joint_90"}) {
            anim::TwoBoneGoal reach = *anim::two_bone_goal(skeleton, end);
            reach.target.target = math::Vec3{0.5f, -0.5f, 0.2f};
            goals->add(reach);
        }
        goal_sets.push_back(std::move(goals));
    }
    measure("Goals::apply (look-at + 2 two-bone)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            goal_sets[c]->apply(poses[c], 0.016f);
        }
    });
    measure("reset_to_rest", joints, [&] {
        for (anim::Pose& pose : poses) {
            pose.reset_to_rest(skeleton);
        }
    });
    measure("to_model (transforms)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            anim::to_model(skeleton, poses[c], std::span{model}.subspan(c * k_joints, k_joints));
        }
    });
    measure("to_model_matrices (skinning)", joints, [&] {
        for (std::size_t c = 0; c < characters; ++c) {
            anim::to_model_matrices(skeleton, poses[c], std::span{matrices}.subspan(c * k_joints, k_joints));
        }
    });

    float sum = 0.0f;
    for (std::size_t i = 0; i < joints; i += 997) {
        sum += model[i].translation.x + matrices[i].columns[3].y + poses[i % characters].stiffness()[0];
    }
    g_sink = sum;
    return 0;
}
