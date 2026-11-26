#pragma once

// Ball Toss: the thrower walks a field of foxes and throws balls at them. Everyone is a physical character in the
// game's own Jolt world (anim::JoltBackend): a ball striking a body becomes a hit (stagger, or fall, lie and get up),
// and balls stay in the world for foxes to trip over. One update: think and animate, step the physics, read the
// bodies, turn ball impacts into hits.

#include "fox.hpp"
#include "playground.hpp"
#include "thrower.hpp"

#include <bytee/anim/error.hpp>
#include <bytee/samples/follow_camera.hpp>
#include <bytee/samples/scene_pass.hpp>
#include <bytee/samples/species.hpp>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <random>
#include <vector>

namespace bytee::samples {

struct GameInput {
    ThrowerInput thrower;
    math::Vec2 turn; // radians this frame (x: right, y: down)
};

struct GameStats {
    int throws = 0;
    int hits = 0;        // balls striking a fox
    int knock_downs = 0; // ...hard enough to knock it down
    int thrower_hits = 0;
    std::size_t balls = 0;
    double update_ms = 0.0;
    double physics_ms = 0.0;
    double worst_ms = 0.0;
};

class Game {
private:
    struct Meshes {
        MeshId light_ball;
        MeshId heavy_ball;
        std::vector<MeshId> crates; // one per Playground::crates()
    };

    std::unique_ptr<Playground> playground_; // first: every character's body lives in it
    Species thrower_species_;
    Species fox_species_;
    Meshes meshes_;
    std::unique_ptr<Thrower> thrower_;
    std::vector<std::unique_ptr<Fox>> foxes_;
    FollowCamera camera_;
    ThrowerOptions options_;
    GameStats stats_;
    std::mt19937 random_{7};
    float autopilot_time_ = 0.0f;
    std::vector<BallView> balls_; // drawing buffers, reused
    std::vector<LineVertex> lines_;

public:
    // Loads the models (CesiumMan.glb, Fox.glb in `assets`) and uploads the meshes to `scene`.
    [[nodiscard]] static anim::Result<std::unique_ptr<Game>> create(const std::filesystem::path& assets,
                                                                    ScenePass& scene);

    Game(std::unique_ptr<Playground> playground, Species thrower, Species fox, Meshes meshes);
    Game(const Game&) = delete;
    Game& operator=(const Game&) = delete;
    ~Game();

    void update(const GameInput& input, float seconds);
    void submit(ScenePass& scene, float aspect);
    // Input for automated runs: walks a circle, throws at the nearest fox, now and then a heavy ball.
    [[nodiscard]] GameInput autopilot(float seconds);

    [[nodiscard]] ThrowerOptions& options() noexcept { return options_; }
    [[nodiscard]] const GameStats& stats() const noexcept { return stats_; }
    [[nodiscard]] float charge() const noexcept { return thrower_->charge(); }

private:
    void react_to_impacts();
    void add_throw_arc();
};

} // namespace bytee::samples
