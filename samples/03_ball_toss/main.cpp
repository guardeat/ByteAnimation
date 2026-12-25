// Ball Toss: character control with an independent upper body, and physical reactions. The thrower (CesiumMan) walks
// where you steer while the torso turns to the aim; hold the left button to wind up, release to throw. Balls are
// bodies in the game's own physics world (BytePhysics); foxes and the thrower are physical characters in it, so
// a ball makes them stagger, or knocks them down to lie and get up, and resting balls trip passing foxes.
//   03_ball_toss [--frames N]                           (--frames: an autopilot plays and the game exits after N
//   frames) 03_ball_toss --screenshot out.ppm [--time seconds]  (no window: the autopilot plays that long, then one
//   frame is
//                                                        rendered at 1280x800 and written)
//
// This file: options, setup, input and the frame loop. The game lives in Game (game.hpp).

#include "game.hpp"
#include "hud.hpp"

#include <bytee/core/log.hpp>
#include <bytee/samples/app.hpp>
#include <bytee/samples/command_line.hpp>
#include <bytee/samples/executable_path.hpp>
#include <bytee/samples/gpu.hpp>
#include <bytee/samples/offscreen.hpp>
#include <bytee/samples/player_input.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <expected>
#include <memory>
#include <optional>
#include <string>

namespace core = bytee::core;
namespace samples = bytee::samples;

namespace {

constexpr float k_frame = 1.0f / 60.0f;
constexpr float k_screenshot_time = 5.0f; // seconds the autopilot plays before a screenshot (--time)

samples::GameInput to_game_input(const samples::PlayerInput& input) {
    return {
        .thrower = {.move = input.move, .run = input.run, .charge = input.primary, .heavy = input.secondary_pressed},
        .turn = input.turn};
}

// No window: the autopilot plays `seconds` in 60 Hz frames, then one frame is rendered to `path`.
int screenshot(const std::string& path, float seconds, core::Logger& logger) {
    std::optional<samples::Gpu> gpu = samples::create_gpu(logger);
    if (!gpu) {
        return 1;
    }
    core::Result<samples::ScenePass> scene = samples::create_scene_pass(gpu->device, samples::k_screenshot_format, 1);
    if (!scene) {
        logger.error("cannot create the pass: {}", scene.error().message());
        return 1;
    }
    bytee::anim::Result<std::unique_ptr<samples::Game>> game =
        samples::Game::create(samples::beside_executable(BYTEE_ANIM_SAMPLE_ASSETS), *scene);
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    const auto frames = static_cast<int>(seconds / k_frame);
    for (int frame = 0; frame < frames; ++frame) {
        (*game)->update((*game)->autopilot(k_frame), k_frame);
    }
    (*game)->submit(*scene, static_cast<float>(samples::k_screenshot_extent.width) /
                                static_cast<float>(samples::k_screenshot_extent.height));
    if (core::Result<void> written = samples::render_to_ppm(gpu->device, *scene, path); !written) {
        logger.error("screenshot failed: {}", written.error().message());
        return 1;
    }
    const samples::GameStats& stats = (*game)->stats();
    logger.info("rendered {:.1f} s ({} hits, {} knock-downs, {} throws) -> {}", static_cast<double>(seconds),
                stats.hits, stats.knock_downs, stats.throws, path);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    core::ConsoleLogSink sink;
    core::Logger logger{sink, core::LogLevel::Info};
    std::expected<samples::CommonOptions, std::string> options =
        samples::CommandLine::parse(argc, argv).and_then(samples::common_options);
    if (!options) {
        logger.error("{}", options.error());
        return 1;
    }
    if (options->screenshot) {
        return screenshot(*options->screenshot, options->time.value_or(k_screenshot_time), logger);
    }

    std::unique_ptr<samples::App> app = samples::App::create({.title = "ByteAnimation — Ball Toss"}, logger);
    if (!app) {
        return 1;
    }
    bytee::anim::Result<std::unique_ptr<samples::Game>> game =
        samples::Game::create(samples::beside_executable(BYTEE_ANIM_SAMPLE_ASSETS), app->scene());
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    samples::PlayerInputReader input_reader;
    const int exit_code = app->run(
        {.update = [&](float seconds) -> core::Result<void> {
             const samples::PlayerInput player = input_reader.read(app->window());
             if (player.action_pressed) {
                 (*game)->options().loose_arms = !(*game)->options().loose_arms;
             }
             (*game)->update(options->max_frames ? (*game)->autopilot(seconds) : to_game_input(player), seconds);
             return {};
         },
         .build_ui =
             [&] {
                 samples::build_hud((*game)->stats(), (*game)->options(), (*game)->charge(),
                                    app->window().is_cursor_captured());
             },
         .submit = [&](samples::ScenePass& scene, float aspect) { (*game)->submit(scene, aspect); }},
        options->max_frames);
    if (exit_code != 0) {
        return exit_code;
    }
    const samples::GameStats& stats = (*game)->stats();
    logger.info("presented {} frames: {} hits, {} knock-downs in {} throws; worst update {:.2f} ms", app->frames(),
                stats.hits, stats.knock_downs, stats.throws, stats.worst_ms);
    return 0;
}
