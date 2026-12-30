#pragma once

// Ball Toss: the thrower walks a field of foxes and throws balls at them. Everyone is a physical character in the
// game's own physics world (BytePhysics): a ball striking a body becomes a hit (stagger, or fall, lie and get up),
// and balls stay in the world for foxes to trip over. One update: think and animate, step the physics, read the
// bodies, turn ball impacts into hits.

#include "fox.hpp"
#include "playground.hpp"
#include "thrower.hpp"

#include <bytee/anim/error.hpp>
#include <bytee/render/assets.hpp>
#include <bytee/render/frame.hpp>
#include <bytee/samples/backdrop.hpp>
#include <bytee/samples/follow_camera.hpp>
#include <bytee/samples/species.hpp>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <random>
#include <span>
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
    // How the things that are no characters are drawn.
    struct Props {
        Backdrop backdrop;
        render::MeshId ball; // of radius 1
        render::MaterialId light_ball;
        render::MaterialId heavy_ball;
        render::StaticGroupId blocks; // the level's
    };

    std::unique_ptr<Playground> playground_; // first: every character's body lives in it
    Species thrower_species_;
    Species fox_species_;
    Props props_;
    std::unique_ptr<Thrower> thrower_;
    std::vector<std::unique_ptr<Fox>> foxes_;
    FollowCamera camera_;
    ThrowerOptions options_;
    GameStats stats_;
    std::mt19937 random_{7};
    float autopilot_time_ = 0.0f;
    std::vector<BallView> balls_; // drawing buffer, reused

public:
    // Loads the models (CesiumMan.glb, Fox.glb in `assets`) and uploads everything drawn to `render_assets`.
    [[nodiscard]] static anim::Result<std::unique_ptr<Game>> create(const std::filesystem::path& assets,
                                                                    render::Assets& render_assets);

    Game(std::unique_ptr<Playground> playground, Species thrower, Species fox, const Props& props);
    Game(const Game&) = delete;
    Game& operator=(const Game&) = delete;
    ~Game();

    void update(const GameInput& input, float seconds);
    // Adds everything visible to `frame`, and returns the camera behind the thrower.
    [[nodiscard]] render::Camera show(render::Frame& frame);
    // Input for automated runs: walks a circle, throws at the nearest fox, now and then a heavy ball.
    [[nodiscard]] GameInput autopilot(float seconds);

    [[nodiscard]] ThrowerOptions& options() noexcept { return options_; }
    [[nodiscard]] const GameStats& stats() const noexcept { return stats_; }
    [[nodiscard]] float charge() const noexcept { return thrower_->charge(); }

private:
    [[nodiscard]] static anim::Result<Props> create_props(render::Assets& assets, std::span<const Block> blocks);
    void react_to_impacts();
    void add_throw_arc(render::Frame& frame) const;
};

} // namespace bytee::samples
