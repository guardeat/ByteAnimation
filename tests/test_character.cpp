// character.hpp: play (inertialized), parameters, layers, events (clip events, contacts), root motion, playback rate.

#include "support/joints.hpp"
#include "support/print.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip_builder.hpp>

#include <doctest/doctest.h>

#include <variant>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::joint;
using bytee::tests::model_of;
using math::Quat;
using math::Vec3;

namespace {

// A 1 s clip: hips walk forward from z = 0 to z = 2 (root motion), the spine turns to `angle`, an event "step" at
// 0.25 s, and the left foot in contact from 0.1 to 0.4 s.
anim::Clip walking_clip(const anim::Skeleton& skeleton, float angle = 0.5f) {
    anim::ClipBuilder builder{skeleton, "walk"};
    builder.translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{0, 1, 2}}})
        .rotation("spine", {{0.0f, Quat{}}, {1.0f, math::from_axis_angle(math::axis::y, angle)}})
        .event("step", 0.25f);
    const anim::Clip clip = *builder.build();
    return *clip.with_contacts({{joint(skeleton, "left_foot"), 0.1f, 0.4f}}, {0.1f});
}

anim::Clip pose_clip(const anim::Skeleton& skeleton, const char* name, float spine_angle) {
    anim::ClipBuilder builder{skeleton, name};
    builder.rotation("spine", {{0.0f, math::from_axis_angle(math::axis::y, spine_angle)}});
    return *builder.build();
}

} // namespace

TEST_CASE("A character shows the rest pose until it plays something") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::Character character{skeleton};
    character.update(0.1f);
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CHECK(math::approx_equal(character.pose().local(i), skeleton.rest_pose()[i]));
    }
    CHECK(character.state() == nullptr);
    CHECK(character.program() == nullptr);
    CHECK(character.events().empty());
}

TEST_CASE("Characters move: a vector of them keeps playing after it grows") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = walking_clip(skeleton);
    std::vector<anim::Character> crowd;
    for (int i = 0; i < 8; ++i) { // growing moves the earlier characters
        crowd.emplace_back(skeleton);
        REQUIRE(crowd.back().play(walk).has_value()); // a clip program cached inside the character
        crowd.back().update(0.1f * static_cast<float>(i));
    }
    anim::Character alone{skeleton};
    REQUIRE(alone.play(walk).has_value());
    alone.update(0.0f);
    crowd.front().update(0.25f);
    alone.update(0.25f);
    CHECK(bytee::tests::max_rotation_error(crowd.front().pose(), alone.pose()) < 1e-6f);
}

TEST_CASE("play() switches at once and the jump fades out") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip left = pose_clip(skeleton, "left", 1.0f);
    const anim::Clip right = pose_clip(skeleton, "right", -1.0f);
    anim::Character character{skeleton, {.halflife = 0.05f}};
    const anim::JointIndex spine = joint(skeleton, "spine");
    REQUIRE(character.play(left).has_value());
    character.update(0.016f);
    character.update(0.016f);
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, 1.0f),
                                     1e-4f));

    REQUIRE(character.play(right).has_value());
    character.update(0.016f);
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, 1.0f),
                                     1e-3f)); // the first frame still shows the old pose
    CHECK(character.is_fading());
    for (int frame = 0; frame < 120; ++frame) {
        character.update(0.016f);
    }
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, -1.0f),
                                     1e-4f));
    CHECK_FALSE(character.is_fading());

    // Playing a clip again reuses its compiled program.
    const anim::Program* first = character.program();
    REQUIRE(character.play(left).has_value());
    REQUIRE(character.play(right).has_value());
    CHECK(character.program() == first);

    // Programs of another skeleton are refused.
    const anim::Skeleton other = bytee::tests::chain(3, {});
    anim::MotionBuilder builder{other};
    const anim::Program foreign = *builder.compile(builder.rest());
    CHECK(character.play(foreign).error().code == anim::ErrorCode::InvalidArgument);
}

TEST_CASE("Parameters reach the program and the layers; layers blend or add, masked") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip left = pose_clip(skeleton, "left", 1.0f);
    const anim::Clip right = pose_clip(skeleton, "right", -1.0f);
    anim::MotionBuilder m{skeleton};
    const anim::ParamId side = m.param("side");
    const anim::Program program = *m.compile(blend(m.clip(left), m.clip(right), side));

    anim::Character character{skeleton};
    REQUIRE(character.play(program).has_value());
    CHECK(character.set("side", 1.0f));
    CHECK_FALSE(character.set("unknown", 1.0f));
    character.update(0.016f);
    const anim::JointIndex spine = joint(skeleton, "spine");
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, -1.0f),
                                     1e-4f));

    // A head-only override layer, and an additive layer turning the spine further.
    anim::ClipBuilder nod_builder{skeleton, "nod"};
    nod_builder.rotation("head", {{0.0f, math::from_axis_angle(math::axis::x, 0.4f)}});
    const anim::Clip nod = *nod_builder.build();
    anim::MotionBuilder nm{skeleton};
    const anim::Program nod_program = *nm.compile(nm.clip(nod));
    std::vector<float> head_only(skeleton.joint_count(), 0.0f);
    head_only[joint(skeleton, "head")] = 1.0f;
    const anim::LayerId nod_layer = *character.add_layer("nod", nod_program, {.mask = head_only});

    const anim::Clip turn = pose_clip(skeleton, "turn", 0.3f);
    anim::MotionBuilder tm{skeleton};
    const anim::Program turn_program = *tm.compile(tm.clip(turn));
    const anim::LayerId turn_layer = *character.add_layer("turn", turn_program, {.weight = 1.0f, .additive = true});
    CHECK(turn_layer != nod_layer);
    CHECK(character.find_layer("turn") == turn_layer);
    CHECK(character.find_layer("nod") == nod_layer);
    CHECK_FALSE(character.find_layer("wave").has_value());

    character.update(0.016f);
    CHECK(math::approx_same_rotation(character.pose().rotations()[joint(skeleton, "head")],
                                     math::from_axis_angle(math::axis::x, 0.4f), 1e-4f));
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, -0.7f),
                                     1e-3f));
    character.set_layer_weight(turn_layer, 0.0f);
    character.set_layer_weight(nod_layer, 0.0f);
    character.update(0.016f);
    CHECK(math::approx_same_rotation(character.pose().rotations()[spine], math::from_axis_angle(math::axis::y, -1.0f),
                                     1e-3f));
    CHECK(math::approx_same_rotation(character.pose().rotations()[joint(skeleton, "head")],
                                     skeleton.rest_pose()[joint(skeleton, "head")].rotation));

    // Masks follow MotionBuilder's rule (one validation); weights must blend.
    const std::vector<float> wrong(3, 1.0f);
    CHECK(character.add_layer("bad", nod_program, {.mask = wrong}).error().message ==
          "layer 'bad': mask has 3 weights, the skeleton 11 joints");
    std::vector<float> too_heavy(skeleton.joint_count(), 1.0f);
    too_heavy[0] = 1.5f;
    CHECK(character.add_layer("bad", nod_program, {.mask = too_heavy}).error().message ==
          "layer 'bad': mask weights must be in [0, 1]");
    CHECK(character.add_layer("bad", nod_program, {.weight = 2.0f}).error().message ==
          "layer 'bad': weight 2 is outside [0, 1]");
}

TEST_CASE("Events: clip events and contacts are reported when playback crosses them, also over the loop") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = walking_clip(skeleton);
    anim::Character character{skeleton};
    REQUIRE(character.play(walk).has_value());
    const auto events_after = [&](float seconds) {
        character.update(seconds);
        return std::vector<anim::CharacterEvent>{character.events().begin(), character.events().end()};
    };
    CHECK(events_after(0.05f).empty());                            // 0 -> 0.05
    std::vector<anim::CharacterEvent> events = events_after(0.1f); // -> 0.15: the foot lands at 0.1
    REQUIRE(events.size() == 1);
    REQUIRE(std::holds_alternative<anim::ContactBegan>(events[0].what));
    CHECK(std::get<anim::ContactBegan>(events[0].what).joint == joint(skeleton, "left_foot"));
    CHECK(events[0].clip == &walk);
    CHECK(events[0].weight == doctest::Approx(1.0f));
    events = events_after(0.15f); // -> 0.3: "step" at 0.25
    REQUIRE(events.size() == 1);
    REQUIRE(std::holds_alternative<anim::ClipEventCrossed>(events[0].what));
    CHECK(std::get<anim::ClipEventCrossed>(events[0].what).name == "step");
    events = events_after(0.6f); // -> 0.9: lift-off at 0.4
    REQUIRE(events.size() == 1);
    CHECK(std::holds_alternative<anim::ContactEnded>(events[0].what));
    events = events_after(0.3f); // -> 1.2 = 0.2 after the loop: lands again at 0.1
    REQUIRE(events.size() == 1);
    CHECK(std::holds_alternative<anim::ContactBegan>(events[0].what));

    // Backwards playback crosses them too.
    character.set_playback_rate(-1.0f);
    events = events_after(0.15f); // 0.2 -> 0.05: contact start at 0.1 crossed backwards
    REQUIRE(events.size() == 1);
    CHECK(std::holds_alternative<anim::ContactBegan>(events[0].what));
}

TEST_CASE("Events come from the clips that dominate a blend") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = walking_clip(skeleton);
    anim::ClipBuilder quiet_builder{skeleton, "quiet"};
    quiet_builder.duration(1.0f).event("whisper", 0.25f);
    const anim::Clip quiet = *quiet_builder.build();
    anim::MotionBuilder m{skeleton};
    const anim::ParamId mix = m.param("mix", 0.2f);
    const anim::Program program = *m.compile(blend(m.clip(walk), m.clip(quiet), mix));
    anim::Character character{skeleton};
    REQUIRE(character.play(program).has_value());
    character.update(0.3f);
    REQUIRE(character.events().size() == 2); // the walk dominates (0.8): its contact and its "step"
    for (const anim::CharacterEvent& event : character.events()) {
        CHECK(event.clip == &walk);
        CHECK(event.weight == doctest::Approx(0.8f));
    }
    character.set("mix", 0.9f);
    character.update(1.0f); // a whole loop: everything of the dominating clip fires once
    REQUIRE(character.events().size() == 1);
    REQUIRE(std::holds_alternative<anim::ClipEventCrossed>(character.events()[0].what));
    CHECK(std::get<anim::ClipEventCrossed>(character.events()[0].what).name == "whisper");
    character.set("mix", 0.5f);
    character.update(1.0f); // nobody above the threshold: the heaviest (the first) reports
    CHECK(character.events().size() == 3);
}

TEST_CASE("Root motion: the root's movement is reported and taken out of the pose, through blends and loops") {
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::Clip walk = walking_clip(skeleton);
    anim::Character character{skeleton, {.root_motion_joint = "hips"}};
    REQUIRE(character.play(walk).has_value());
    const anim::JointIndex hips = joint(skeleton, "hips");
    character.update(0.25f);
    CHECK(math::approx_equal(character.root_motion().translation, Vec3{0, 0, 0.5f}));
    CHECK(math::approx_equal(character.pose().translations()[hips], Vec3{0, 1, 0})); // stays at the rest x / z
    // Over the loop seam: 0.25 -> 1.25 is a whole loop: 2 m.
    character.update(1.0f);
    CHECK(math::approx_equal(character.root_motion().translation, Vec3{0, 0, 2.0f}, 1e-4f));
    CHECK(math::approx_same_rotation(character.root_motion().rotation, Quat{}));

    // Through a blend with a standing clip: half the speed.
    const anim::Clip stand = pose_clip(skeleton, "stand", 0.0f);
    anim::MotionBuilder m{skeleton};
    const anim::Program half = *m.compile(blend(m.clip(walk), m.clip(stand), 0.5f));
    anim::Character blended{skeleton, {.root_motion_joint = "hips", .extract_root_motion = false}};
    REQUIRE(blended.play(half).has_value());
    blended.update(0.5f);
    CHECK(math::approx_equal(blended.root_motion().translation, Vec3{0, 0, 0.5f}, 1e-4f));
    CHECK(blended.pose().translations()[hips].z > 0.0f); // not extracted: the pose keeps it
    CHECK(blended.extracted_motion() == Vec3{});
}

TEST_CASE("extracted_motion is what the pose lost, in model space") {
    // Hips under a root that turns the rig a quarter to the left and halves it, moving up and forward.
    anim::SkeletonBuilder joints;
    joints
        .add({.name = "root",
              .rest = {.rotation = math::from_axis_angle(math::axis::y, math::k_half_pi), .scale = {0.5f, 0.5f, 0.5f}}})
        .add({.name = "hips", .parent = "root", .rest = {.translation = {0, 1, 0}}});
    const anim::Skeleton skeleton = *joints.build();
    anim::ClipBuilder builder{skeleton, "leap"};
    builder.translation("hips", {{0.0f, Vec3{0, 1, 0}}, {1.0f, Vec3{0, 3, 2}}});
    const anim::Clip leap = *builder.build();
    anim::Character character{skeleton, {.root_motion_joint = "hips"}};
    CHECK(character.extracted_motion() == Vec3{});
    REQUIRE(character.play(leap).has_value());
    character.update(0.5f);
    CHECK(math::approx_equal(character.extracted_motion(), Vec3{0.5f, 0, 0}, 1e-4f)); // the pose keeps the height
    // Pose and motion together are the clip's movement.
    const Vec3 hips = model_of(skeleton, character.pose())[joint(skeleton, "hips")].translation;
    CHECK(math::approx_equal(hips + character.extracted_motion(), Vec3{0.5f, 1, 0}, 1e-4f));
}
