// Fox Hunt: a small third-person game on ByteAnimation. The hunter (CesiumMan) aims with the mouse and holds the gun
// out along the aim (two-bone IK); foxes wander, look around and flee (their own clips, inertialized switches); a shot
// fox drops as a ragdoll (anim::PhysicalCharacter in a JoltWorld).
//   02_fox_hunt [--frames N]                           (--frames: an autopilot plays and the game exits after N frames)
//   02_fox_hunt --screenshot out.ppm [--time seconds]  (no window: the autopilot plays that long, then one frame is
//                                                       rendered at 1280x800 and written)
//
// This file: options, setup, input and the frame loop. The game lives in Game (game.hpp).

#include "game.hpp"
#include "gpu.hpp"
#include "hud.hpp"
#include "imgui_pass.hpp"
#include "imgui_session.hpp"
#include "offscreen.hpp"
#include "sample_window.hpp"
#include "scene_pass.hpp"

#include <bytee/core/log.hpp>
#include <bytee/render/graph/render_graph.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <imgui.h>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace core = bytee::core;
namespace math = bytee::math;
namespace render = bytee::render;
namespace rhi = bytee::render::rhi;
namespace samples = bytee::samples;

namespace {

constexpr uint32_t k_frames_in_flight = 2;
constexpr float k_frame = 1.0f / 60.0f;
constexpr float k_mouse_turn = 0.0025f; // radians per screen point

struct Options {
    std::optional<uint64_t> max_frames;
    std::optional<std::string> screenshot;
    float time = 6.0f; // seconds the autopilot plays before a screenshot
};

std::optional<Options> parse_options(int argc, char** argv, core::Logger& logger) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string_view name{argv[i]};
        if (i + 1 >= argc) {
            logger.error("unknown or incomplete option '{}'", name);
            return std::nullopt;
        }
        const std::string_view value{argv[++i]};
        if (name == "--frames") {
            uint64_t frames = 0;
            if (std::from_chars(value.data(), value.data() + value.size(), frames).ec != std::errc{}) {
                logger.error("--frames needs a count, not '{}'", value);
                return std::nullopt;
            }
            options.max_frames = frames;
        } else if (name == "--screenshot") {
            options.screenshot = std::string{value};
        } else if (name == "--time") {
            options.time = std::strtof(std::string{value}.c_str(), nullptr);
        } else {
            logger.error("unknown option '{}'", name);
            return std::nullopt;
        }
    }
    return options;
}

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

core::Result<void> render_frame(rhi::Device& device, rhi::Swapchain& swapchain, render::RenderGraph& graph,
                                samples::ScenePass& scene, samples::ImGuiPass& hud, rhi::SwapchainFrame frame) {
    graph.reset();
    const render::TextureRef backbuffer = graph.import_texture(
        "backbuffer", frame.texture, {.before = rhi::ResourceState::Undefined, .after = rhi::ResourceState::Present});
    scene.set_target(backbuffer);
    graph.add_pass("Scene", scene);
    hud.set_target(backbuffer);
    graph.add_pass("HUD", hud);
    core::Result<rhi::CommandList> commands = graph.record();
    if (!commands) {
        return std::move(commands).error();
    }
    BYTEE_TRY(device.present(swapchain, std::move(*commands)));
    return {};
}

} // namespace

int main(int argc, char** argv) {
    core::ConsoleLogSink sink;
    core::Logger logger{sink, core::LogLevel::Info};
    const std::optional<Options> options = parse_options(argc, argv, logger);
    if (!options) {
        return 1;
    }
    if (options->screenshot) {
        return screenshot(*options->screenshot, options->time, logger);
    }

    core::Result<samples::SampleWindow> window =
        samples::create_sample_window("ByteAnimation — Fox Hunt", {.width = 1280, .height = 800});
    if (!window) {
        logger.error("{}", window.error().message());
        return 1;
    }
    std::optional<samples::Gpu> gpu = samples::create_gpu(logger);
    if (!gpu) {
        return 1;
    }
    rhi::Device& device = gpu->device;
    core::Result<rhi::Swapchain> swapchain = device.create_swapchain(
        {.window = window->native(), .extent = window->framebuffer_extent(), .frames_in_flight = k_frames_in_flight});
    if (!swapchain) {
        logger.error("cannot create a swapchain: {}", swapchain.error().message());
        return 1;
    }
    const samples::ImGuiSession imgui_session{*window};
    core::Result<samples::ScenePass> scene =
        samples::create_scene_pass(device, swapchain->format(), k_frames_in_flight);
    core::Result<samples::ImGuiPass> hud = samples::create_imgui_pass(device, swapchain->format(), k_frames_in_flight);
    if (!scene || !hud) {
        logger.error("cannot create the passes: {}", (!scene ? scene.error() : hud.error()).message());
        return 1;
    }
    bytee::anim::Result<std::unique_ptr<samples::Game>> game = samples::Game::create(BYTEE_ANIM_SAMPLE_ASSETS, *scene);
    if (!game) {
        logger.error("{}", game.error().message);
        return 1;
    }
    render::RenderGraph graph{device};
    InputReader input_reader;
    logger.info("Fox Hunt on {} at {}x{}", device.adapter().name, swapchain->extent().width,
                swapchain->extent().height);

    using Clock = std::chrono::steady_clock;
    Clock::time_point last_time = Clock::now();
    uint64_t frames = 0;
    while (!window->should_close() && (!options->max_frames || frames < *options->max_frames)) {
        window->poll_events();
        const Clock::time_point now = Clock::now();
        const float seconds = std::min(std::chrono::duration<float>(now - last_time).count(), 0.1f);
        last_time = now;

        swapchain->resize(window->framebuffer_extent()); // no-op unless the size changed
        core::Result<rhi::SwapchainFrame> frame = swapchain->acquire();
        if (!frame) {
            logger.error("acquire failed: {}", frame.error().message());
            return 1;
        }
        if (!frame->is_valid()) {
            window->wait_events(); // minimized: sleep until something happens instead of spinning
            continue;
        }

        imgui_session.new_frame();
        const samples::GameInput input = options->max_frames ? (*game)->autopilot() : input_reader.read(*window);
        (*game)->update(input, seconds);
        samples::build_hud((*game)->stats(), window->is_cursor_captured());
        ImGui::Render();

        const core::Extent2D extent = swapchain->extent();
        (*game)->submit(*scene, static_cast<float>(extent.width) / static_cast<float>(extent.height));
        if (auto rendered = render_frame(device, *swapchain, graph, *scene, *hud, *frame); !rendered) {
            logger.error("frame failed: {}", rendered.error().message());
            return 1;
        }
        ++frames;
    }
    if (auto idle = device.wait_idle(); !idle) {
        logger.error("{}", idle.error().message());
        return 1;
    }
    const samples::GameStats& stats = (*game)->stats();
    logger.info("presented {} frames, {} foxes in {} shots; worst update {:.2f} ms (animation {:.2f}, physics {:.2f}, "
                "spawning {:.2f})",
                frames, stats.kills, stats.shots, stats.worst.total(), stats.worst.animation, stats.worst.physics,
                stats.worst.spawning);
    return 0;
}
