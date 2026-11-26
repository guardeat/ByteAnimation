// Fox Hunt: a small third-person game on ByteAnimation. The hunter (CesiumMan) aims with the mouse and holds the gun
// out along the aim (two-bone IK); foxes wander, look around and flee (their own clips, inertialized switches); a shot
// fox drops as a ragdoll (anim::PhysicalCharacter in a JoltWorld).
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
#include <bytee/samples/gpu.hpp>
#include <bytee/samples/offscreen.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <cstdint>
#include <expected>
#include <imgui.h>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace core = bytee::core;
namespace math = bytee::math;
namespace samples = bytee::samples;

namespace {

constexpr float k_frame = 1.0f / 60.0f;
constexpr float k_mouse_turn = 0.0025f; // radians per screen point

constexpr float k_screenshot_time = 6.0f; // seconds the autopilot plays before a screenshot (--time)

// The player's input this frame. Clicking captures the mouse (that click does not shoot); Escape frees it.
class InputReader {
private:
    std::optional<samples::CursorPosition> last_cursor_;
    bool was_down_ = false;

public:
    samples::GameInput read(const samples::SampleWindow& window) {
        samples::GameInput input;
        const bool down = window.is_mouse_button_down(samples::MouseButton::Left);
        const bool clicked = down && !was_down_;
        was_down_ = down;
        if (window.is_key_down(samples::Key::Escape)) {
            window.set_cursor_captured(false);
        }
        if (!window.is_cursor_captured()) {
            last_cursor_.reset();
            if (clicked && !ImGui::GetIO().WantCaptureMouse) {
                window.set_cursor_captured(true);
            }
            return input;
        }
        const samples::CursorPosition cursor = window.cursor_position();
        if (last_cursor_) {
            input.turn = math::Vec2{static_cast<float>(cursor.x - last_cursor_->x),
                                    static_cast<float>(cursor.y - last_cursor_->y)} *
                         k_mouse_turn;
        }
        last_cursor_ = cursor;
        input.fire = clicked;
        input.move.run = window.is_key_down(samples::Key::LeftShift);
        input.move.move = {
            (window.is_key_down(samples::Key::D) ? 1.0f : 0.0f) - (window.is_key_down(samples::Key::A) ? 1.0f : 0.0f),
            (window.is_key_down(samples::Key::W) ? 1.0f : 0.0f) - (window.is_key_down(samples::Key::S) ? 1.0f : 0.0f)};
        return input;
    }
};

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
    bytee::anim::Result<std::unique_ptr<samples::Game>> game = samples::Game::create(BYTEE_ANIM_SAMPLE_ASSETS, *scene);
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    const auto frames = static_cast<int>(seconds / k_frame);
    for (int frame = 0; frame < frames; ++frame) {
        (*game)->update((*game)->autopilot(), k_frame);
    }
    const samples::Game& played = **game;
    (*game)->submit(*scene, static_cast<float>(samples::k_screenshot_extent.width) /
                                static_cast<float>(samples::k_screenshot_extent.height));
    if (core::Result<void> written = samples::render_to_ppm(gpu->device, *scene, path); !written) {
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
        samples::Game::create(BYTEE_ANIM_SAMPLE_ASSETS, app->scene());
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    InputReader input_reader;
    const int exit_code =
        app->run({.update = [&](float seconds) -> core::Result<void> {
                      const samples::GameInput input =
                          options->max_frames ? (*game)->autopilot() : input_reader.read(app->window());
                      (*game)->update(input, seconds);
                      return {};
                  },
                  .build_ui = [&] { samples::build_hud((*game)->stats(), app->window().is_cursor_captured()); },
                  .submit = [&](samples::ScenePass& scene, float aspect) { (*game)->submit(scene, aspect); }},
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
