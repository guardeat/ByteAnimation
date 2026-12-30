// Fox Hunt: a small third-person game on ByteAnimation. The hunter (CesiumMan) aims with the mouse and holds the gun
// out along the aim (two-bone IK); foxes wander, look around and flee (their own clips, inertialized switches); a shot
// fox drops as a ragdoll (anim::PhysicalCharacter in a BytePhysics world).
//   02_fox_hunt [--frames N]                           (--frames: an autopilot plays and the game exits after N frames)
//   02_fox_hunt --screenshot out.ppm [--time seconds]  (no window: the autopilot plays that long, then one frame is
//                                                       rendered at 1280x800 and written)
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

#include <cstdint>
#include <expected>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace core = bytee::core;
namespace render = bytee::render;
namespace samples = bytee::samples;

namespace {

constexpr float k_frame = 1.0f / 60.0f;

// The game's controls: WASD moves, the mouse aims, clicking shoots.
samples::GameInput to_game_input(const samples::PlayerInput& input) {
    return {.move = {.move = input.move, .run = input.run}, .turn = input.turn, .fire = input.primary_pressed};
}

constexpr float k_screenshot_time = 6.0f; // seconds the autopilot plays before a screenshot (--time)

// No window: the autopilot plays `seconds` in 60 Hz frames, then one frame is rendered to `path`.
int screenshot(const std::string& path, float seconds, core::Logger& logger) {
    std::optional<samples::Gpu> gpu = samples::create_gpu(logger);
    if (!gpu) {
        return 1;
    }
    std::optional<render::Renderer> renderer = samples::create_offscreen_renderer(gpu->device, logger);
    if (!renderer) {
        return 1;
    }
    bytee::anim::Result<std::unique_ptr<samples::Game>> game =
        samples::Game::create(samples::beside_executable(BYTEE_ANIM_SAMPLE_ASSETS), renderer->assets());
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    const auto frames = static_cast<int>(seconds / k_frame);
    for (int frame = 0; frame < frames; ++frame) {
        (*game)->update((*game)->autopilot(), k_frame);
    }
    const samples::Game& played = **game;
    render::Frame view;
    const render::Camera camera = (*game)->show(view);
    if (core::Result<void> written = samples::render_to_ppm(gpu->device, *renderer, view, camera, path); !written) {
        logger.error("screenshot failed: {}", written.error().message());
        return 1;
    }
    logger.info("rendered {:.1f} s ({} foxes, {} shots) -> {}", static_cast<double>(seconds), played.stats().kills,
                played.stats().shots, path);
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

    std::unique_ptr<samples::App> app = samples::App::create({.title = "ByteAnimation — Fox Hunt"}, logger);
    if (!app) {
        return 1;
    }
    bytee::anim::Result<std::unique_ptr<samples::Game>> game =
        samples::Game::create(samples::beside_executable(BYTEE_ANIM_SAMPLE_ASSETS), app->assets());
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    const int exit_code =
        app->run({.update = [&](float seconds) -> core::Result<void> {
                      const samples::GameInput input =
                          options->max_frames ? (*game)->autopilot()
                                              : to_game_input(samples::read_player_input(app->window(), app->input()));
                      (*game)->update(input, seconds);
                      return {};
                  },
                  .build_ui = [&] { samples::build_hud((*game)->stats(), app->window().is_cursor_captured()); },
                  .show = [&](render::Frame& frame) { return (*game)->show(frame); }},
                 options->max_frames);
    if (exit_code != 0) {
        return exit_code;
    }
    const samples::GameStats& stats = (*game)->stats();
    logger.info("presented {} frames, {} foxes in {} shots; worst update {:.2f} ms (animation {:.2f}, physics {:.2f}, "
                "spawning {:.2f})",
                app->frames(), stats.kills, stats.shots, stats.worst.total(), stats.worst.animation,
                stats.worst.physics, stats.worst.spawning);
    return 0;
}
