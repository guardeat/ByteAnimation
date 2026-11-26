// The per-frame core: sampling, programs, the character frame, goals and local -> model.

#include "suites.hpp"

#include <bytee/anim/anim.hpp>

#include <cstddef>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

namespace bytee::benchmarks {

namespace {

void bench_sample(Harness& harness, Scene& scene) {
    harness.measure("Clip::sample (all channels)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            scene.clip.sample(static_cast<float>(c) * 0.0137f, scene.poses[c]); // characters at different times
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

// Updates and evaluates one program state per character.
void bench_program(Harness& harness, Scene& scene, std::string_view name, const anim::Program& program) {
    std::vector<anim::ProgramState> states(scene.characters, anim::ProgramState{program});
    harness.measure(name, scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            states[c].update(0.016f + static_cast<float>(c) * 1e-6f);
            states[c].evaluate(scene.poses[c]);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

// A typical locomotion program: walk / run blend, an upper-body layer and an additive lean.
anim::Program locomotion_program(anim::MotionBuilder& m, const Scene& scene) {
    const anim::ParamId speed = m.param("speed", 0.4f);
    const anim::Motion move = blend(m.clip(scene.clip), m.clip(scene.clip_b), speed);
    const anim::Motion layered = blend(move, m.clip(scene.clip_c), 0.7f, m.subtree_mask(scene.skeleton.name(1)));
    return *m.compile(additive(layered, m.clip(scene.clip_b, {.speed = 0.5f}), 0.3f));
}

// A 2D locomotion blend space: idle in the middle, four directions at speed 1 and 3 (9 samples).
anim::Program blend_space_program(anim::MotionBuilder& m, const Scene& scene) {
    const anim::ParamId x = m.param("x", 0.7f);
    const anim::ParamId y = m.param("y", 1.9f);
    std::vector<anim::BlendSample2D> samples{{{0.0f, 0.0f}, m.clip(scene.clip)}};
    for (const float radius : {1.0f, 3.0f}) {
        for (const math::Vec2 direction : {math::Vec2{1, 0}, math::Vec2{-1, 0}, math::Vec2{0, 1}, math::Vec2{0, -1}}) {
            samples.push_back({direction * radius, m.clip(samples.size() % 2 == 0 ? scene.clip_b : scene.clip_c)});
        }
    }
    return *m.compile(m.blend_space(x, y, samples));
}

// The full per-character frame: program, fade, root motion and events.
void bench_character(Harness& harness, const Scene& scene, const anim::Program& program) {
    std::vector<std::unique_ptr<anim::Character>> characters;
    characters.reserve(scene.characters);
    for (std::size_t c = 0; c < scene.characters; ++c) {
        characters.push_back(
            std::make_unique<anim::Character>(scene.skeleton, anim::CharacterOptions{.root_motion_joint = "joint_0"}));
        static_cast<void>(characters.back()->play(program));
    }
    harness.measure("Character::update (program above)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (const std::unique_ptr<anim::Character>& character : characters) {
            character->update(0.016f);
            sum += checksum(character->pose());
        }
        return sum;
    });
}

// IK after the animation: a look-at and two two-bone goals (hands / feet), solved per character.
void bench_goals(Harness& harness, Scene& scene) {
    std::vector<std::unique_ptr<anim::Goals>> goal_sets;
    goal_sets.reserve(scene.characters);
    for (std::size_t c = 0; c < scene.characters; ++c) {
        auto goals = std::make_unique<anim::Goals>(scene.skeleton);
        anim::LookAtGoal look = *anim::look_at_goal(scene.skeleton, "joint_10");
        look.target.target = math::Vec3{1.0f, 2.0f, 3.0f};
        goals->add(look);
        for (const char* end : {"joint_70", "joint_90"}) {
            anim::TwoBoneGoal reach = *anim::two_bone_goal(scene.skeleton, end);
            reach.target.target = math::Vec3{0.5f, -0.5f, 0.2f};
            goals->add(reach);
        }
        goal_sets.push_back(std::move(goals));
    }
    harness.measure("Goals::apply (look-at + 2 two-bone)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            goal_sets[c]->apply(scene.poses[c], 0.016f);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

void bench_to_model(Harness& harness, Scene& scene) {
    harness.measure("reset_to_rest", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (anim::Pose& pose : scene.poses) {
            pose.reset_to_rest(scene.skeleton);
            sum += checksum(pose);
        }
        return sum;
    });
    std::vector<math::Transform> model(scene.joints());
    harness.measure("to_model (transforms)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            const std::span<math::Transform> out = std::span{model}.subspan(c * k_joints, k_joints);
            anim::to_model(scene.skeleton, scene.poses[c], out);
            sum += out.back().translation.x;
        }
        return sum;
    });
    std::vector<math::Mat4> matrices(scene.joints());
    harness.measure("to_model_matrices (skinning)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            const std::span<math::Mat4> out = std::span{matrices}.subspan(c * k_joints, k_joints);
            anim::to_model_matrices(scene.skeleton, scene.poses[c], out);
            sum += out.back().columns[3].y;
        }
        return sum;
    });
}

} // namespace

void run_core(Harness& harness, Scene& scene) {
    bench_sample(harness, scene);
    anim::MotionBuilder locomotion_builder{scene.skeleton};
    const anim::Program locomotion = locomotion_program(locomotion_builder, scene);
    bench_program(harness, scene, "ProgramState::evaluate (5 nodes)", locomotion);
    anim::MotionBuilder space_builder{scene.skeleton};
    bench_program(harness, scene, "blend space 2D (9 samples)", blend_space_program(space_builder, scene));
    bench_character(harness, scene, locomotion);
    bench_goals(harness, scene);
    bench_to_model(harness, scene);
}

} // namespace bytee::benchmarks
