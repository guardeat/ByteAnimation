// physics_jolt module: JoltBackend in a Jolt system the game owns. The test plays the game: it initializes Jolt itself,
// builds its own PhysicsSystem with its own layers and ground, steps it, and puts characters into it through the
// backend. (This test links Jolt directly; the library never exposes it.)

#include "support/physics.hpp"
#include "support/skeletons.hpp"

#include <bytee/anim/detail/ragdoll.hpp>
#include <bytee/anim/jolt_backend.hpp>
#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/ragdoll.hpp>

// Jolt.h must come before every other Jolt header.
// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
// clang-format on
#include <doctest/doctest.h>

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#include <array>
#include <concepts>
#include <cstddef>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::frames_in;
using bytee::tests::k_frame;
using bytee::tests::model_of;

namespace {

// The game's object layers: scenery, props and characters (ragdolls), the last two in one moving broad-phase layer.
// The ragdoll layer is deliberately not JoltWorld's (1), so the test sees the backend use the layer it was given.
namespace game_layers {
constexpr JPH::ObjectLayer k_static = 0;
constexpr JPH::ObjectLayer k_props = 1;
constexpr JPH::ObjectLayer k_ragdolls = 2;
} // namespace game_layers

namespace game_broad_phase {
constexpr JPH::BroadPhaseLayer k_static{0};
constexpr JPH::BroadPhaseLayer k_moving{1};
} // namespace game_broad_phase

class GameBroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return layer == game_layers::k_static ? game_broad_phase::k_static : game_broad_phase::k_moving;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
        return layer == game_broad_phase::k_static ? "static" : "moving";
    }
#endif
};

// Everything collides except scenery with scenery.
class GameObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad_phase) const override {
        return layer != game_layers::k_static || broad_phase != game_broad_phase::k_static;
    }
};

class GameObjectPairs final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return a != game_layers::k_static || b != game_layers::k_static;
    }
};

// The game's Jolt setup: Jolt's registry (the game's, not the library's), a system with its layers and a ground whose
// top is at y = 0, stepped by the game.
struct GameWorld {
    struct Registry {
        Registry() {
            JPH::RegisterDefaultAllocator();
            JPH::Factory::sInstance = new JPH::Factory();
            JPH::RegisterTypes();
        }
        ~Registry() {
            JPH::UnregisterTypes();
            delete JPH::Factory::sInstance;
            JPH::Factory::sInstance = nullptr;
        }
        Registry(const Registry&) = delete;
        Registry& operator=(const Registry&) = delete;
    };

    Registry registry; // first: Jolt stays initialized until every member below is gone
    GameBroadPhaseLayers broad_phase_layers;
    GameObjectVsBroadPhase object_vs_broad_phase;
    GameObjectPairs object_pairs;
    JPH::TempAllocatorImpl temp_allocator{4 * 1024 * 1024};
    JPH::JobSystemSingleThreaded job_system{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;

    GameWorld() {
        system.Init(1024, 0, 4096, 4096, broad_phase_layers, object_vs_broad_phase, object_pairs);
        const JPH::BodyCreationSettings ground{new JPH::BoxShape(JPH::Vec3{50.0f, 1.0f, 50.0f}),
                                               JPH::RVec3{0.0f, -1.0f, 0.0f}, JPH::Quat::sIdentity(),
                                               JPH::EMotionType::Static, game_layers::k_static};
        REQUIRE_FALSE(system.GetBodyInterface().CreateAndAddBody(ground, JPH::EActivation::DontActivate).IsInvalid());
    }

    void step() { system.Update(k_frame, 1, &temp_allocator, &job_system); }
    [[nodiscard]] std::size_t bodies() const { return system.GetNumBodies(); }
    [[nodiscard]] std::size_t constraints() const { return system.GetConstraints().size(); }

    // The object layer and collision group of every body on a layer other than the ground's.
    [[nodiscard]] std::set<JPH::ObjectLayer> moving_layers() const {
        std::set<JPH::ObjectLayer> layers;
        for_each_moving([&](const JPH::Body& body) { layers.insert(body.GetObjectLayer()); });
        return layers;
    }
    [[nodiscard]] std::set<JPH::CollisionGroup::GroupID> moving_groups() const {
        std::set<JPH::CollisionGroup::GroupID> groups;
        for_each_moving([&](const JPH::Body& body) { groups.insert(body.GetCollisionGroup().GetGroupID()); });
        return groups;
    }

private:
    template <class Function_>
        requires std::invocable<Function_, const JPH::Body&>
    void for_each_moving(Function_ function) const {
        JPH::BodyIDVector ids;
        system.GetBodies(ids);
        for (const JPH::BodyID id : ids) {
            const JPH::BodyLockRead lock{system.GetBodyLockInterfaceNoLock(), id};
            if (lock.GetBody().GetObjectLayer() != game_layers::k_static) {
                function(lock.GetBody());
            }
        }
    }
};

// A humanoid character standing in `backend` with its feet just above the game's ground.
anim::PhysicalCharacter make_character(anim::JoltBackend& backend, const anim::Skeleton& skeleton,
                                       math::Vec3 position = {0, 0.4f, 0}) {
    anim::Result<anim::PhysicalCharacter> created = anim::PhysicalCharacter::create(
        backend, skeleton, anim::Pose{skeleton}, {.translation = position}, {.reactions = {.get_up_delay = {}}});
    REQUIRE(created.has_value());
    return *std::move(created);
}

// Game frames for `seconds`: the character drives, then the game steps its system.
void run(GameWorld& world, anim::PhysicalCharacter& character, const anim::Pose& animated, float seconds) {
    for (int frame = 0; frame < frames_in(seconds); ++frame) {
        character.update(animated, k_frame);
        world.step();
    }
}

std::vector<math::Transform> world_joints(const anim::Skeleton& skeleton, const anim::PhysicalCharacter& character) {
    anim::Pose pose{skeleton};
    character.read_pose(pose);
    std::vector<math::Transform> model = model_of(skeleton, pose);
    for (math::Transform& joint : model) {
        joint.translation = math::transform_point(character.placement(), joint.translation);
    }
    return model;
}

// Whether a character standing at `position` holds its hips where the rest pose puts them: its motors sag it
// millimeters, never centimeters.
bool hips_held(const anim::Skeleton& skeleton, const anim::PhysicalCharacter& character, math::Vec3 position) {
    const anim::JointIndex hips = bytee::tests::joint(skeleton, "hips");
    const math::Vec3 rest = model_of(skeleton, anim::Pose{skeleton})[hips].translation + position;
    return math::approx_equal(world_joints(skeleton, character)[hips].translation, rest, 0.015f);
}

} // namespace

TEST_CASE("A held character stands in the game's system, its bodies on the game's ragdoll layer") {
    GameWorld world;
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::size_t parts = anim::make_ragdoll_desc(skeleton)->parts.size();
    anim::JoltBackend backend{world.system, {.object_layer = game_layers::k_ragdolls}};
    anim::PhysicalCharacter character = make_character(backend, skeleton);
    CHECK(world.bodies() == 1 + parts);
    CHECK(world.moving_layers() == std::set<JPH::ObjectLayer>{game_layers::k_ragdolls});

    run(world, character, anim::Pose{skeleton}, 1.0f);
    CHECK(character.state() == anim::ReactionState::Animated);
    CHECK(hips_held(skeleton, character, {0, 0.4f, 0}));
}

TEST_CASE("A knocked-down character falls onto the game's ground and lies there") {
    GameWorld world;
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    anim::JoltBackend backend{world.system, {.object_layer = game_layers::k_ragdolls}};
    anim::PhysicalCharacter character = make_character(backend, skeleton);
    const anim::Pose animated{skeleton};
    character.hit(bytee::tests::joint(skeleton, "head"), {0, 0, -120}); // ~1.7 m/s for 70 kg: knocked down
    CHECK(character.state() == anim::ReactionState::Falling);
    bool lying = false;
    for (int frame = 0; frame < frames_in(8.0f) && !lying; ++frame) {
        character.update(animated, k_frame);
        world.step();
        lying = character.state() == anim::ReactionState::Lying;
    }
    REQUIRE(lying);
    run(world, character, animated, 0.5f);
    CHECK(character.state() == anim::ReactionState::Lying); // no getting up by itself (get_up_delay: none)
    const std::vector<math::Transform> shown = world_joints(skeleton, character);
    CHECK(shown[bytee::tests::joint(skeleton, "hips")].translation.y < 0.5f); // on its back: down from 1.4 m...
    for (anim::JointIndex i = 0; i < skeleton.joint_count(); ++i) {
        CAPTURE(skeleton.name(i));
        CHECK(shown[i].translation.y > -0.02f); // ...onto the game's ground, not through it
    }
}

TEST_CASE("Destroying characters and the backend removes their bodies and root anchors from the game's system") {
    GameWorld world;
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const anim::RagdollDesc desc = *anim::make_ragdoll_desc(skeleton);
    const std::size_t parts = desc.parts.size();
    const std::size_t bodies = world.bodies(); // the game's ground
    const std::size_t constraints = world.constraints();
    {
        anim::JoltBackend backend{world.system, {.object_layer = game_layers::k_ragdolls}};
        std::optional<anim::detail::Ragdoll> ragdoll = *anim::detail::Ragdoll::create(
            backend, skeleton, desc, {.translation = {3, 0.4f, 0}}, anim::Pose{skeleton});
        std::optional<anim::PhysicalCharacter> character = make_character(backend, skeleton);
        // Per ragdoll: a body per part; a joint per part but the root, plus the root's anchor.
        CHECK(world.bodies() == bodies + 2 * parts);
        CHECK(world.constraints() == constraints + 2 * parts);
        run(world, *character, anim::Pose{skeleton}, 0.25f);
        ragdoll.reset();
        CHECK(world.bodies() == bodies + parts);
        CHECK(world.constraints() == constraints + parts);
        character.reset();
        CHECK(world.bodies() == bodies);
        CHECK(world.constraints() == constraints);

        // A ragdoll created through the interface and never destroyed goes with its backend.
        const std::array<anim::BodyDesc, 2> build{
            anim::BodyDesc{.world = {.translation = {0, 1, 0}}, .from = {}, .to = {0, 0.3f, 0}, .radius = 0.1f},
            anim::BodyDesc{
                .world = {.translation = {0, 1.3f, 0}}, .from = {}, .to = {0, 0.3f, 0}, .radius = 0.1f, .parent = 0}};
        REQUIRE(backend.create_ragdoll({.bodies = build, .motors = {}}).has_value());
        CHECK(world.bodies() == bodies + 2);
        CHECK(world.constraints() == constraints + 2);
    }
    CHECK(world.bodies() == bodies);
    CHECK(world.constraints() == constraints);
    world.step(); // the system steps on without the removed bodies and anchors
}

TEST_CASE("Two backends share one game system: each ragdoll gets its own collision group") {
    GameWorld world;
    const anim::Skeleton skeleton = bytee::tests::humanoid();
    const std::size_t parts = anim::make_ragdoll_desc(skeleton)->parts.size();
    anim::JoltBackend heroes{world.system, {.object_layer = game_layers::k_ragdolls}};
    anim::JoltBackend extras{world.system, {.object_layer = game_layers::k_props}};
    anim::PhysicalCharacter hero = make_character(heroes, skeleton, {-2, 0.4f, 0});
    std::optional<anim::PhysicalCharacter> extra = make_character(extras, skeleton, {2, 0.4f, 0});
    CHECK(world.bodies() == 1 + 2 * parts);
    CHECK(world.moving_layers() == std::set<JPH::ObjectLayer>{game_layers::k_props, game_layers::k_ragdolls});
    // Ragdolls of separate backends must not share a group id: Jolt would filter their bodies as one ragdoll's.
    CHECK(world.moving_groups().size() == 2);

    extra->fall();
    for (int frame = 0; frame < frames_in(2.0f); ++frame) {
        hero.update(anim::Pose{skeleton}, k_frame);
        extra->update(anim::Pose{skeleton}, k_frame);
        world.step();
    }
    CHECK(hero.state() == anim::ReactionState::Animated); // the other backend's fall leaves it standing
    CHECK(hips_held(skeleton, hero, {-2, 0.4f, 0}));
    extra.reset();
    CHECK(world.bodies() == 1 + parts);
}
