// Plays the clips of a skinned glTF character: GPU skinning, the skeleton drawn on top (colored by stiffness) and an
// ImGui timeline. Drag with the left mouse button to orbit, W / S to zoom.
//   01_clip_player [model.glb] [--frames N]   (default: the Khronos sample models; --frames: exit after N frames,
//                                              automated runs also switch models and clips)
//   01_clip_player [model.glb] --screenshot out.ppm [--time seconds]   (no window: renders the first model's first
//                                              clip at that time, 1280x800, and writes the image)
//
// This file: setup and the frame loop. The animation lives in Player (player.hpp), the panel in player_ui.hpp.

#include "character_model.hpp"
#include "gpu.hpp"
#include "imgui_pass.hpp"
#include "imgui_session.hpp"
#include "options.hpp"
#include "orbit_camera.hpp"
#include "player.hpp"
#include "player_ui.hpp"
#include "sample_window.hpp"
#include "scene_pass.hpp"
#include "screenshot.hpp"

#include <bytee/core/log.hpp>
#include <bytee/render/graph/render_graph.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <expected>
#include <imgui.h>
#include <optional>
#include <string>
#include <utility>

namespace anim = bytee::anim;
namespace core = bytee::core;
namespace render = bytee::render;
namespace rhi = bytee::render::rhi;
namespace samples = bytee::samples;

namespace {

constexpr uint32_t k_frames_in_flight = 2;

// Automated runs orbit, show the second model a third of the way in, turn on the look-at goal halfway, blend the last
// clip with the first (synced) two thirds of the way in, and knock the character down five sixths of the way.
// Returns the model to switch to, if it is time.
std::optional<std::size_t> automate(samples::Player& player, samples::OrbitCamera& camera, uint64_t frame,
                                    uint64_t max_frames, std::size_t model_count) {
    camera.yaw += 0.01f;
    if (frame == 2 * max_frames / 3 && player.clip_count() > 1) {
        player.play(player.clip_count() - 1, 0);
    }
    if (frame == max_frames / 2) {
        player.controls().look_at = true;
    }
    if (frame == 5 * max_frames / 6) {
        player.start_physics();
        player.knock_down();
    }
    if (frame == max_frames / 3 && model_count > 1) {
        return 1;
    }
    return std::nullopt;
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
    const std::expected<samples::Options, std::string> options = samples::parse_options(argc, argv);
    if (!options) {
        logger.error("{}", options.error());
        return 1;
    }
    std::size_t current_model = 0;
    anim::Result<samples::CharacterModel> loaded = samples::load_character_model(options->models[0].path);
    if (!loaded) {
        logger.error("{}", loaded.error().message);
        return 1;
    }
    std::optional<samples::Player> player{std::in_place, *std::move(loaded)};

    player->controls().look_at = options->look_at;
    player->controls().stiffness_scale = options->stiffness.value_or(1.0f);
    if (options->screenshot) {
        if (options->look_at || options->time) {
            player->set_time(options->time.value_or(0.0f));
            player->update(0.0f);
        }
        if (options->ragdoll) { // simulate in 60 Hz frames with the clip paused
            player->controls().playing = false;
            player->start_physics();
            player->knock_down();
            for (float t = 0.0f; t < *options->ragdoll; t += 1.0f / 60.0f) {
                player->update(1.0f / 60.0f);
            }
        }
        return samples::render_screenshot(*player, *options->screenshot, logger);
    }

    core::Result<samples::SampleWindow> window =
        samples::create_sample_window("ByteAnimation — 01_clip_player", {.width = 1280, .height = 800});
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
    core::Result<samples::MeshId> mesh = scene->add_mesh(player->model().vertices, player->model().indices);
    if (!mesh) {
        logger.error("cannot upload '{}': {}", player->model().name, mesh.error().message());
        return 1;
    }
    render::RenderGraph graph{device};
    samples::OrbitCamera camera;
    camera.frame(player->center(), player->size());
    samples::OrbitControls camera_controls;
    logger.info("rendering '{}' on {} at {}x{}", player->model().name, device.adapter().name, swapchain->extent().width,
                swapchain->extent().height);

    using Clock = std::chrono::steady_clock;
    Clock::time_point last_time = Clock::now();
    uint64_t frames = 0;
    while (!window->should_close() && (!options->max_frames || frames < *options->max_frames)) {
        window->poll_events();
        const Clock::time_point now = Clock::now();
        const float seconds = std::min(std::chrono::duration<float>(now - last_time).count(), 0.1f);
        last_time = now;

        camera_controls.update(camera, *window, seconds, player->size());
        std::optional<std::size_t> switch_to;
        if (options->max_frames) {
            switch_to = automate(*player, camera, frames, *options->max_frames, options->models.size());
        }
        player->update(seconds);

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
        if (const std::optional<std::size_t> picked =
                samples::build_player_ui(*player, options->models, current_model)) {
            switch_to = picked;
        }
        ImGui::Render();

        const core::Extent2D extent = swapchain->extent();
        samples::show_player(*scene, *mesh, *player, camera,
                             static_cast<float>(extent.width) / static_cast<float>(extent.height));
        if (auto rendered = render_frame(device, *swapchain, graph, *scene, *hud, *frame); !rendered) {
            logger.error("frame failed: {}", rendered.error().message());
            return 1;
        }
        ++frames;

        if (switch_to) {
            anim::Result<samples::CharacterModel> next =
                samples::load_character_model(options->models[*switch_to].path);
            if (!next) {
                logger.error("{}", next.error().message);
                continue;
            }
            if (auto idle = device.wait_idle(); !idle) { // the GPU may still read the old model's buffers
                logger.error("{}", idle.error().message());
                return 1;
            }
            player.emplace(*std::move(next));
            scene->clear_meshes();
            mesh = scene->add_mesh(player->model().vertices, player->model().indices);
            if (!mesh) {
                logger.error("cannot upload '{}': {}", player->model().name, mesh.error().message());
                return 1;
            }
            current_model = *switch_to;
            camera.frame(player->center(), player->size());
            logger.info("showing '{}'", player->model().name);
        }
    }
    if (auto idle = device.wait_idle(); !idle) {
        logger.error("{}", idle.error().message());
        return 1;
    }
    logger.info("presented {} frames", frames);
    return 0;
}
