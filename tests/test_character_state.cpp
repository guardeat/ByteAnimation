// character.hpp: reaching into a character — its skeleton, program state, layer states and goals — the fade's
// halflife, refused programs and clips, and the per-update event cap. (Playing, layers, events, root motion:
// test_character.cpp.)

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/programs.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <string>
#include <variant>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::compile_clip;
using bytee::tests::joint;
using math::Quat;

namespace {

// Blending toward a layer of weight 1 and composing the pose round the clip's rotations by float noise only.
constexpr float k_rounding = 1e-5f;

// `joint` turning about X from 0 to `angle` over 1 s.
anim::Clip turning_clip(const anim::Skeleton& skeleton, const char* name, const char* joint, float angle) {
    anim::ClipBuilder builder{skeleton, name};
    builder.rotation(joint, {{0.0f, Quat{}}, {1.0f, math::from_axis_angle(math::axis::x, angle)}});
    const anim::Result<anim::Clip> clip = builder.build();
    REQUIRE(clip.has_value());
    return *clip;
}

} // namespace

TEST_CASE("A character hands out its skeleton, its program's state and its goals") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = turning_clip(skeleton, "walk", "spine", 1.0f);
    const anim::Program program = compile_clip(skeleton, walk);
    anim::Character character{skeleton};
    const anim::Character& view = character;
    CHECK(&view.skeleton() == &skeleton);
    CHECK(view.state() == nullptr);

    REQUIRE(character.play(program).has_value());
    REQUIRE(character.state() != nullptr);
    CHECK(&character.state()->program() == &program);
    CHECK(view.state() == character.state());
    CHECK(view.program() == &program);
    // Advanced control through the state: the clip's time is the character's to set.
    character.state()->set_clip_time(0, 0.5f);
    character.update(0.0f);
    CHECK(math::approx_same_rotation(character.pose().rotations()[joint(skeleton, "spine")],
                                     math::from_axis_angle(math::axis::x, 0.5f), k_rounding));

    CHECK(view.goals().size() == 0);
    static_cast<void>(character.goals().add(*anim::look_at_goal(skeleton, "head")));
    CHECK(view.goals().size() == 1);
}

TEST_CASE("layer_state is the layer's own program state, at a stable address") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = turning_clip(skeleton, "walk", "spine", 1.0f);
    const anim::Clip nod = turning_clip(skeleton, "nod", "head", 0.8f);
    const anim::Program walk_program = compile_clip(skeleton, walk);
    const anim::Program nod_program = compile_clip(skeleton, nod);
    anim::Character character{skeleton};
    REQUIRE(character.play(walk_program).has_value());
    std::vector<float> head_only(skeleton.joint_count(), 0.0f);
    head_only[joint(skeleton, "head")] = 1.0f;
    const anim::LayerId layer = *character.add_layer("nod", nod_program, {.mask = head_only});

    anim::ProgramState& state = character.layer_state(layer);
    CHECK(&state.program() == &nod_program);
    for (int i = 0; i < 8; ++i) { // more layers: the vector of layers grows, the state stays where it is
        REQUIRE(character.add_layer("extra_" + std::to_string(i), nod_program, {.weight = 0.0f}).has_value());
    }
    CHECK(&character.layer_state(layer) == &state);

    // The layer's clock moves alone: the base keeps its time.
    character.update(0.25f);
    state.set_clip_time(0, 0.75f);
    character.update(0.0f);
    CHECK(state.clip_time(0) == 0.75f);
    CHECK(character.state()->clip_time(0) == 0.25f);
    const anim::JointIndex head = joint(skeleton, "head");
    const anim::JointIndex spine = joint(skeleton, "spine");
    CHECK(math::approx_same_rotation(character.pose().rotations()[head], nod.sample_joint(head, 0.75f).rotation,
                                     k_rounding));
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], walk.sample_joint(spine, 0.25f).rotation,
                                     k_rounding));
}

TEST_CASE("set_halflife changes how fast the next play() jump fades") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip still = turning_clip(skeleton, "still", "spine", 0.0f);
    anim::ClipBuilder bent_builder{skeleton, "bent"};
    bent_builder.rotation("spine", {{0.0f, math::from_axis_angle(math::axis::x, 1.0f)}});
    const anim::Clip bent = *bent_builder.build();
    const anim::JointIndex spine = joint(skeleton, "spine");

    anim::Character quick{skeleton};
    quick.set_halflife(0.025f);
    anim::Character built_quick{skeleton, {.halflife = 0.025f}};
    anim::Character slow{skeleton}; // the default, 0.1 s
    for (anim::Character* character : {&quick, &built_quick, &slow}) {
        REQUIRE(character->play(still).has_value());
        character->update(0.016f);
        character->update(0.016f);
        REQUIRE(character->play(bent).has_value());
        for (int frame = 0; frame < 4; ++frame) {
            character->update(0.016f);
        }
    }
    // Setting the halflife later is the same as constructing with it: the same fade, bit for bit.
    CHECK(quick.pose().rotations()[spine] == built_quick.pose().rotations()[spine]);
    const Quat target = math::from_axis_angle(math::axis::x, 1.0f);
    const float quick_error = math::angle_between(quick.pose().rotations()[spine], target);
    const float slow_error = math::angle_between(slow.pose().rotations()[spine], target);
    CHECK(quick_error < 0.5f * slow_error); // a quarter of the halflife: much closer after the same frames
}

TEST_CASE("Programs and clips of another skeleton are refused with InvalidArgument") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Skeleton other = bytee::tests::chain(3, {.translation = {0, 1, 0}});
    const anim::Clip foreign_clip = turning_clip(other, "foreign", "joint_1", 1.0f);
    const anim::Program foreign_program = compile_clip(other, foreign_clip);
    anim::Character character{skeleton};

    const anim::Result<void> played = character.play(foreign_clip);
    REQUIRE_FALSE(played.has_value());
    CHECK(played.error().code == anim::ErrorCode::InvalidArgument);
    CHECK(character.program() == nullptr); // nothing started

    const anim::Result<anim::LayerId> layer = character.add_layer("foreign", foreign_program);
    REQUIRE_FALSE(layer.has_value());
    CHECK(layer.error().code == anim::ErrorCode::InvalidArgument);
    CHECK(layer.error().message == "layer 'foreign': the program was compiled for another skeleton");
    CHECK_FALSE(character.find_layer("foreign").has_value());
}

TEST_CASE("At most k_max_events events are reported per update, the earliest first") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    constexpr std::size_t k_events = anim::Character::k_max_events + 6;
    anim::ClipBuilder builder{skeleton, "busy"};
    builder.duration(1.0f);
    for (std::size_t i = 0; i < k_events; ++i) {
        builder.event("e" + std::to_string(i), (static_cast<float>(i) + 0.5f) / static_cast<float>(k_events));
    }
    const anim::Clip busy = *builder.build();
    anim::Character character{skeleton};
    REQUIRE(character.play(busy).has_value());
    character.update(1.0f); // a whole loop crosses every event
    REQUIRE(character.events().size() == anim::Character::k_max_events);
    for (std::size_t i = 0; i < anim::Character::k_max_events; ++i) {
        REQUIRE(std::holds_alternative<anim::ClipEventCrossed>(character.events()[i].what));
        CHECK(std::get<anim::ClipEventCrossed>(character.events()[i].what).name == "e" + std::to_string(i));
    }
    character.update(0.5f / static_cast<float>(k_events) + 0.0001f); // a fresh update: the cap starts over
    CHECK(character.events().size() == 1);
}
