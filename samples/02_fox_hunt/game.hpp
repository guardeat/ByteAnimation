#pragma once

// Fox Hunt: the hunter walks a field of foxes and shoots them; a hit fox drops as a ragdoll (anim::PhysicalCharacter),
// others nearby flee, and new foxes come in from the edge of the field.

#include "fox.hpp"
#include "hunter.hpp"

#include <bytee/physics/fixed_stepper.hpp>
#include <bytee/physics/world.hpp>
#include <bytee/render/assets.hpp>
#include <bytee/render/frame.hpp>
#include <bytee/samples/backdrop.hpp>
#include <bytee/samples/follow_camera.hpp>
#include <bytee/samples/species.hpp>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <random>
#include <vector>

namespace bytee::samples {

struct GameInput {
    HunterInput move;
    math::Vec2 turn; // radians this frame (x: right, y: down)
    bool fire = false;
};

// Milliseconds one update spent per phase.
struct FrameCost {
    double animation = 0.0; // the hunter and the foxes: thinking, animating, driving their ragdolls
    double physics = 0.0;   // the world's step
    double spawning = 0.0;  // new foxes (their ragdolls)
    [[nodiscard]] double total() const noexcept { return animation + physics + spawning; }
};

struct GameStats {
    int kills = 0;
    int shots = 0;
    std::size_t foxes = 0;  // alive
    std::size_t bodies = 0; // in the physics world
    float seconds = 0.0f;
    FrameCost last;  // the last update
    FrameCost worst; // the update with the highest total so far
};

class Game {
private:
    struct Gun {
        render::MeshId mesh;
        render::MaterialId material;
    };
    struct Tracer {
        math::Vec3 from;
        math::Vec3 to;
        float age = 0.0f; // seconds
    };

    physics::World world_ = *physics::World::create(); // first: the foxes' bodies live in it
    physics::FixedStepper stepper_;                    // 60 Hz steps, whatever the frame rate
    Species hunter_species_;
    Species fox_species_;
    Backdrop backdrop_;
    Gun gun_;
    Hunter hunter_;
    std::vector<std::unique_ptr<Fox>> foxes_;
    FollowCamera camera_;
    std::vector<Tracer> tracers_;
    GameStats stats_;
    float reload_ = 0.0f; // seconds until the next shot
    std::mt19937 random_{20261124};

public:
    static constexpr std::size_t k_fox_count = 7;

    // The hunter is CesiumMan, the foxes Fox, from `assets`; their meshes and the gun's go to `render_assets`.
    [[nodiscard]] static anim::Result<std::unique_ptr<Game>> create(const std::filesystem::path& assets,
                                                                    render::Assets& render_assets);
    Game(Species hunter, Species fox, const Backdrop& backdrop, const Gun& gun);
    Game(const Game&) = delete;
    Game& operator=(const Game&) = delete;

    void update(const GameInput& input, float seconds);
    // Input that turns toward the nearest fox and fires once it is in the crosshair (automated runs).
    [[nodiscard]] GameInput autopilot() const noexcept;
    // Adds everything visible to `frame`, and returns the camera behind the hunter.
    [[nodiscard]] render::Camera show(render::Frame& frame) const;

    [[nodiscard]] const GameStats& stats() const noexcept { return stats_; }

private:
    void fire();
    void spawn_foxes();
};

} // namespace bytee::samples
