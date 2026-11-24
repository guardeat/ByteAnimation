// Threading (architecture §11): shared skeletons, clips and programs are read from many threads at once; characters
// owned by different threads never touch each other. Results match single-threaded evaluation bit for bit. Run under
// the tsan preset, this is what checks those claims.

#include "support/joints.hpp"
#include "support/locomotion.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>

#include <doctest/doctest.h>

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <thread>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;

namespace {

constexpr std::size_t k_characters = 8;
constexpr std::size_t k_threads = 4;
constexpr int k_frames = 300;

// FNV-1a over the bits of floats: equal hashes mean (with overwhelming likelihood) bitwise equal inputs.
class Hash {
private:
    std::uint64_t value_ = 14695981039346656037ull;

public:
    void add(float value) noexcept { value_ = (value_ ^ std::bit_cast<std::uint32_t>(value)) * 1099511628211ull; }
    void add(std::initializer_list<float> values) noexcept {
        for (const float value : values) {
            add(value);
        }
    }
    void add(const math::Transform& t) noexcept {
        add({t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w,
             t.scale.x, t.scale.y, t.scale.z});
    }
    void add(const anim::Pose& pose) noexcept {
        for (anim::JointIndex i = 0; i < pose.joint_count(); ++i) {
            add(pose.local(i));
            add(pose.stiffness()[i]);
        }
    }

    [[nodiscard]] std::uint64_t value() const noexcept { return value_; }
};

// What a character showed over all its frames.
struct Outcome {
    std::uint64_t frames_hash = 0; // every frame's pose and root motion
    std::size_t events = 0;
};

// A character playing the shared locomotion, set up on the calling thread.
std::unique_ptr<anim::Character> make_character(const bytee::tests::Locomotion& locomotion) {
    auto character =
        std::make_unique<anim::Character>(locomotion.skeleton, anim::CharacterOptions{.root_motion_joint = "hips"});
    locomotion.set_up(*character);
    return character;
}

// Runs character `index` (each its own speeds and frame time, so characters differ) for every frame.
Outcome animate(anim::Character& character, std::size_t index) {
    const float frame_seconds = (1.0f + 0.1f * static_cast<float>(index)) / 60.0f;
    Hash hash;
    Outcome outcome;
    for (int frame = 0; frame < k_frames; ++frame) {
        character.set("speed", std::fmod(0.5f * static_cast<float>(index) + 0.02f * static_cast<float>(frame), 4.5f));
        character.update(frame_seconds);
        hash.add(character.pose());
        const anim::RootMotion& root = character.root_motion();
        hash.add({root.translation.x, root.translation.y, root.translation.z});
        outcome.events += character.events().size();
    }
    outcome.frames_hash = hash.value();
    return outcome;
}

// The shared clips sampled and converted to model space with the shared skeleton at many times.
std::uint64_t read_shared(const bytee::tests::Locomotion& locomotion, anim::JointIndex head, anim::JointIndex foot) {
    const anim::Skeleton& skeleton = locomotion.skeleton;
    anim::Pose pose{skeleton};
    std::vector<math::Transform> model(skeleton.joint_count());
    Hash hash;
    for (int step = 0; step < 500; ++step) {
        const float time = 0.0071f * static_cast<float>(step);
        for (const anim::Clip* clip : {&locomotion.walk, &locomotion.run, &locomotion.wave}) {
            clip->sample(time, pose);
            anim::to_model(skeleton, pose, model);
            hash.add(model[head]);
            hash.add(clip->phase_at(time));
            hash.add(clip->in_contact(foot, time) ? 1.0f : 0.0f);
        }
    }
    return hash.value();
}

} // namespace

TEST_CASE("Characters sharing one program run on several threads exactly as on one") {
    const bytee::tests::Locomotion locomotion;

    std::vector<Outcome> expected;
    for (std::size_t index = 0; index < k_characters; ++index) {
        expected.push_back(animate(*make_character(locomotion), index));
    }

    // Each worker owns characters index % k_threads == worker, and writes only their outcomes.
    std::vector<std::unique_ptr<anim::Character>> characters;
    for (std::size_t index = 0; index < k_characters; ++index) {
        characters.push_back(make_character(locomotion));
    }
    std::vector<Outcome> outcomes(k_characters);
    {
        std::vector<std::thread> workers;
        for (std::size_t worker = 0; worker < k_threads; ++worker) {
            workers.emplace_back([&, worker] {
                for (std::size_t index = worker; index < k_characters; index += k_threads) {
                    outcomes[index] = animate(*characters[index], index);
                }
            });
        }
        for (std::thread& thread : workers) {
            thread.join();
        }
    }

    for (std::size_t index = 0; index < k_characters; ++index) {
        CAPTURE(index);
        CHECK(outcomes[index].frames_hash == expected[index].frames_hash);
        CHECK(outcomes[index].events == expected[index].events);
        CHECK(outcomes[index].events > 0);
    }
    // Characters differ from each other (the comparison above is not trivially true).
    CHECK(expected[0].frames_hash != expected[1].frames_hash);
}

TEST_CASE("Skeletons and clips are read from several threads at once") {
    const bytee::tests::Locomotion locomotion;
    const anim::JointIndex head = joint(locomotion.skeleton, "head");
    const anim::JointIndex foot = joint(locomotion.skeleton, "left_foot");
    const std::uint64_t expected = read_shared(locomotion, head, foot);

    std::vector<std::uint64_t> results(k_threads);
    {
        std::vector<std::thread> readers;
        for (std::size_t reader = 0; reader < k_threads; ++reader) {
            readers.emplace_back([&, reader] { results[reader] = read_shared(locomotion, head, foot); });
        }
        for (std::thread& thread : readers) {
            thread.join();
        }
    }
    for (const std::uint64_t result : results) {
        CHECK(result == expected);
    }
}
