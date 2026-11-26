// Synced blend spaces and layered characters.

#include "suites.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <cstddef>
#include <memory>
#include <vector>

namespace bytee::benchmarks {

namespace {

// `clip` with two sync markers (two steps per cycle), as synced locomotion clips have.
anim::Clip with_steps(const anim::Clip& clip) {
    return *clip.with_contacts({}, {0.0f, clip.duration() * 0.5f});
}

// A 1D speed blend space over three synced clips (walk, jog, run), between walk and jog.
void bench_synced_blend_space(Harness& harness, Scene& scene) {
    const anim::Clip walk = with_steps(scene.clip);
    const anim::Clip jog = with_steps(scene.clip_b);
    const anim::Clip run = with_steps(scene.clip_c);
    anim::MotionBuilder m{scene.skeleton};
    const anim::ParamId speed = m.param("speed", 1.6f);
    const anim::Program program = *m.compile(
        m.blend_space(speed, {{1.0f, m.clip(walk)}, {2.5f, m.clip(jog)}, {4.0f, m.clip(run)}}, {.sync = true}));
    std::vector<anim::ProgramState> states(scene.characters, anim::ProgramState{program});
    harness.measure("blend space 1D synced (3 clips)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            states[c].update(0.016f + static_cast<float>(c) * 1e-6f);
            states[c].evaluate(scene.poses[c]);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

// A character playing a clip with an upper-body layer (another clip) blended over it.
void bench_layered_character(Harness& harness, const Scene& scene) {
    anim::MotionBuilder m{scene.skeleton};
    const anim::Program base = *m.compile(m.clip(scene.clip));
    anim::MotionBuilder layer_builder{scene.skeleton};
    const anim::Program wave = *layer_builder.compile(layer_builder.clip(scene.clip_c));
    const std::vector<float> upper_body = subtree_weights(scene.skeleton, 1);
    std::vector<std::unique_ptr<anim::Character>> characters;
    characters.reserve(scene.characters);
    for (std::size_t c = 0; c < scene.characters; ++c) {
        characters.push_back(std::make_unique<anim::Character>(scene.skeleton));
        static_cast<void>(characters.back()->play(base));
        static_cast<void>(characters.back()->add_layer("wave", wave, {.weight = 0.8f, .mask = upper_body}));
    }
    harness.measure("Character::update (masked layer)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (const std::unique_ptr<anim::Character>& character : characters) {
            character->update(0.016f);
            sum += checksum(character->pose());
        }
        return sum;
    });
}

} // namespace

void run_motion(Harness& harness, Scene& scene) {
    bench_synced_blend_space(harness, scene);
    bench_layered_character(harness, scene);
}

} // namespace bytee::benchmarks
