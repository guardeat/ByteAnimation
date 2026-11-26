#pragma once

// A game's own Jolt setup for the JoltBackend tests (test_jolt_backend.cpp, test_physics_backends.cpp): the test plays
// the game, so it initializes Jolt itself, owns its system and steps it. Only test executables linking Jolt include it.

#include "support/physics.hpp"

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
#include <concepts>
#include <cstddef>
#include <set>

namespace bytee::tests {

// The game's object layers: scenery, props and characters (ragdolls), the last two in one moving broad-phase layer.
// The ragdoll layer is deliberately not JoltWorld's (1), so the test sees the backend use the layer it was given.
namespace game_layers {
inline constexpr JPH::ObjectLayer k_static = 0;
inline constexpr JPH::ObjectLayer k_props = 1;
inline constexpr JPH::ObjectLayer k_ragdolls = 2;
} // namespace game_layers

namespace game_broad_phase {
inline constexpr JPH::BroadPhaseLayer k_static{0};
inline constexpr JPH::BroadPhaseLayer k_moving{1};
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

} // namespace bytee::tests
