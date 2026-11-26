// physics_backend.hpp, called directly: both Jolt backends — JoltWorld (a world of its own) and JoltBackend (a game's
// Jolt system) — keep the PhysicsBackend contract the same way: creating and refusing builds, reading, placing,
// pushing, driving, sleeping and destroying ragdolls. (Characters on them: test_jolt_backend.cpp and the physics
// tests; the contract against a scripted backend: test_physical_character.cpp.)

#include "support/jolt_game.hpp"
#include "support/physics.hpp"

#include <bytee/anim/jolt_backend.hpp>
#include <bytee/anim/jolt_world.hpp>
#include <bytee/anim/physics_backend.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cstddef>
#include <span>

namespace anim = bytee::anim;
namespace math = bytee::math;
using bytee::tests::frames_in;
using bytee::tests::k_frame;
using math::Vec3;

namespace {

// Both backends with a ground whose top is at y = 0 and the default gravity, -9.81 m/s².
struct OwnWorld {
    anim::JoltWorld world;

    OwnWorld() { REQUIRE(world.add_ground(0.0f).has_value()); }
    anim::PhysicsBackend& backend() { return world; }
    void step() { world.step(k_frame); }
    [[nodiscard]] std::size_t bodies() const { return world.body_count(); }
};

struct GameSystem {
    bytee::tests::GameWorld game;
    anim::JoltBackend jolt{game.system, {.object_layer = bytee::tests::game_layers::k_ragdolls}};

    anim::PhysicsBackend& backend() { return jolt; }
    void step() { game.step(); }
    [[nodiscard]] std::size_t bodies() const { return game.bodies(); }
};

constexpr float k_mass = 2.0f;       // kg, each body
constexpr float k_placed = 1e-5f;    // meters / radians: placing and reading back round through Jolt's centers of mass
constexpr float k_motor_sag = 0.01f; // meters: a 20 Hz motor holding 4 kg against gravity sags about a millimeter

// Two upright capsules, the root's frame `root` meters up the Y axis and the second one stacked on it.
std::array<anim::BodyDesc, 2> stack_at(Vec3 root) {
    return {
        anim::BodyDesc{.world = {.translation = root}, .from = {}, .to = {0, 0.3f, 0}, .radius = 0.1f, .mass = k_mass},
        anim::BodyDesc{.world = {.translation = root + Vec3{0, 0.3f, 0}},
                       .from = {},
                       .to = {0, 0.3f, 0},
                       .radius = 0.1f,
                       .mass = k_mass,
                       .parent = 0}};
}

std::array<math::Transform, 2> read_bodies(const anim::PhysicsBackend& backend, anim::RagdollHandle ragdoll) {
    std::array<math::Transform, 2> bodies;
    backend.read(ragdoll, bodies);
    return bodies;
}

void check_placed(const std::array<math::Transform, 2>& read, const std::array<anim::BodyDesc, 2>& expected) {
    for (std::size_t i = 0; i < read.size(); ++i) {
        CHECK(math::approx_equal(read[i].translation, expected[i].world.translation, k_placed));
        CHECK(math::approx_same_rotation(read[i].rotation, expected[i].world.rotation, k_placed));
    }
}

} // namespace

TEST_CASE_TEMPLATE("A backend creates, reads, places, pushes and destroys ragdolls", Backend_, OwnWorld, GameSystem) {
    Backend_ world;
    anim::PhysicsBackend& backend = world.backend();
    const std::size_t scenery = world.bodies();
    const std::array<anim::BodyDesc, 2> build = stack_at({0, 1, 0});
    const anim::Result<anim::RagdollHandle> created = backend.create_ragdoll({.bodies = build, .motors = {}});
    REQUIRE(created.has_value());
    const anim::RagdollHandle ragdoll = *created;
    CHECK(world.bodies() == scenery + 2);
    check_placed(read_bodies(backend, ragdoll), build);
    CHECK(backend.max_speed(ragdoll) == 0.0f); // created at rest...
    CHECK_FALSE(backend.is_asleep(ragdoll));   // ...and awake

    // An impulse changes the body's velocity by impulse / mass at once.
    backend.add_impulse(ragdoll, 1, {1, 0, 0});
    CHECK(backend.max_speed(ragdoll) == doctest::Approx(1.0f / k_mass));

    // Teleporting places every body and stops all motion.
    const std::array<anim::BodyDesc, 2> moved = stack_at({2, 1, 0});
    backend.teleport(ragdoll, std::array{moved[0].world, moved[1].world});
    check_placed(read_bodies(backend, ragdoll), moved);
    CHECK(backend.max_speed(ragdoll) == 0.0f);

    backend.destroy_ragdoll(ragdoll);
    CHECK(world.bodies() == scenery);
    world.step(); // the world steps on without the removed bodies and anchor
}

TEST_CASE_TEMPLATE("Motors hold a ragdoll; without them it falls, comes to rest and sleeps until driven", Backend_,
                   OwnWorld, GameSystem) {
    Backend_ world;
    anim::PhysicsBackend& backend = world.backend();
    const anim::RagdollHandle ragdoll = *backend.create_ragdoll({.bodies = stack_at({0, 1, 0}), .motors = {}});
    const auto drive_all = [&](Vec3 root, float stiffness) {
        const std::array<anim::BodyDesc, 2> target = stack_at(root);
        backend.drive(ragdoll, std::array{anim::BodyDrive{.target = target[0].world, .stiffness = stiffness},
                                          anim::BodyDrive{.target = {}, .stiffness = stiffness}});
    };
    const auto run = [&](float seconds) {
        for (int frame = 0; frame < frames_in(seconds); ++frame) {
            world.step();
        }
    };

    // The root's motors pull it to its target and hold it there against gravity.
    const Vec3 held{0.5f, 1, 0};
    drive_all(held, 1.0f);
    run(1.0f);
    CHECK(math::approx_equal(read_bodies(backend, ragdoll)[0].translation, held, k_motor_sag));

    // Motors off: it falls to the ground...
    drive_all(held, 0.0f);
    run(0.75f);
    CHECK(read_bodies(backend, ragdoll)[0].translation.y < 0.5f);
    // ...comes to rest and is put to sleep by the engine.
    bool asleep = false;
    for (int frame = 0; frame < frames_in(10.0f) && !asleep; ++frame) {
        world.step();
        asleep = backend.is_asleep(ragdoll);
    }
    REQUIRE(asleep);
    CHECK(backend.max_speed(ragdoll) < 0.05f);
    drive_all(held, 0.0f);
    CHECK(backend.is_asleep(ragdoll)); // motors off: nothing to wake for
    drive_all(held, 0.5f);
    CHECK_FALSE(backend.is_asleep(ragdoll)); // any motor on wakes it
    backend.destroy_ragdoll(ragdoll);
}

TEST_CASE_TEMPLATE("A backend refuses builds it cannot make with InvalidArgument", Backend_, OwnWorld, GameSystem) {
    Backend_ world;
    anim::PhysicsBackend& backend = world.backend();
    const std::size_t scenery = world.bodies();
    const auto refusal = [&](std::span<const anim::BodyDesc> bodies) {
        const anim::Result<anim::RagdollHandle> created = backend.create_ragdoll({.bodies = bodies, .motors = {}});
        REQUIRE_FALSE(created.has_value());
        CHECK(created.error().code == anim::ErrorCode::InvalidArgument);
        return created.error().message;
    };
    CHECK(refusal({}) == "ragdoll build: body 0 must be the root");
    std::array<anim::BodyDesc, 2> rootless = stack_at({0, 1, 0});
    rootless[0].parent = 1;
    CHECK(refusal(rootless) == "ragdoll build: body 0 must be the root");
    std::array<anim::BodyDesc, 2> self_parent = stack_at({0, 1, 0});
    self_parent[1].parent = 1;
    CHECK(refusal(self_parent) == "ragdoll build: body 1 needs an earlier parent");
    CHECK(world.bodies() == scenery); // nothing was created
}
