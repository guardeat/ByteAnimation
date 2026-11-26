#include <bytee/samples/app.hpp>

#include <algorithm>
#include <chrono>
#include <imgui.h>
#include <string>
#include <utility>

namespace bytee::samples {

namespace rhi = render::rhi;

std::unique_ptr<App> App::create(const AppDesc& desc, core::Logger& logger) {
    core::Result<SampleWindow> window = create_sample_window(desc.title, desc.size);
    if (!window) {
        logger.error("{}", window.error().message());
        return nullptr;
    }
    std::optional<Gpu> created_gpu = create_gpu(logger);
    if (!created_gpu) {
        return nullptr;
    }
    // Moved to the heap before anything points at its device: the app then takes it without moving the device.
    auto gpu = std::make_unique<Gpu>(*std::move(created_gpu));
    core::Result<rhi::Swapchain> swapchain = gpu->device.create_swapchain({.window = window->native(),
                                                                           .extent = window->framebuffer_extent(),
                                                                           .frames_in_flight = desc.frames_in_flight});
    if (!swapchain) {
        logger.error("cannot create a swapchain: {}", swapchain.error().message());
        return nullptr;
    }
    // ImGui's context first: the HUD pass builds its font texture from it. The session keeps the GLFW window, which
    // moving the SampleWindow into the app does not change.
    auto imgui = std::make_unique<ImGuiSession>(*window);
    core::Result<ScenePass> scene = create_scene_pass(gpu->device, swapchain->format(), desc.frames_in_flight);
    core::Result<ImGuiPass> hud = create_imgui_pass(gpu->device, swapchain->format(), desc.frames_in_flight);
    if (!scene || !hud) {
        logger.error("cannot create the passes: {}", (!scene ? scene.error() : hud.error()).message());
        return nullptr;
    }
    logger.info("{} on {} at {}x{}", desc.title, gpu->device.adapter().name, swapchain->extent().width,
                swapchain->extent().height);
    return std::make_unique<App>(Key{}, logger, *std::move(window), std::move(gpu), *std::move(swapchain),
                                 std::move(imgui), *std::move(scene), *std::move(hud));
}

App::App(Key, core::Logger& logger, SampleWindow window, std::unique_ptr<Gpu> gpu, rhi::Swapchain swapchain,
         std::unique_ptr<ImGuiSession> imgui, ScenePass scene, ImGuiPass hud)
    : logger_(&logger)
    , window_(std::move(window))
    , gpu_(std::move(gpu))
    , swapchain_(std::move(swapchain))
    , imgui_(std::move(imgui))
    , scene_(std::move(scene))
    , hud_(std::move(hud))
    , graph_(std::make_unique<render::RenderGraph>(gpu_->device)) {}

App::~App() = default;

int App::run(const FrameCallbacks& callbacks, std::optional<std::uint64_t> max_frames) {
    using Clock = std::chrono::steady_clock;
    Clock::time_point last_time = Clock::now();
    while (!window_.should_close() && (!max_frames || frames_ < *max_frames)) {
        window_.poll_events();
        const Clock::time_point now = Clock::now();
        const float seconds = std::min(std::chrono::duration<float>(now - last_time).count(), 0.1f);
        last_time = now;

        swapchain_.resize(window_.framebuffer_extent()); // no-op unless the size changed
        core::Result<rhi::SwapchainFrame> frame = swapchain_.acquire();
        if (!frame) {
            logger_->error("acquire failed: {}", frame.error().message());
            return 1;
        }
        if (!frame->is_valid()) {
            window_.wait_events(); // minimized: sleep until something happens instead of spinning
            continue;
        }
        imgui_->new_frame();
        if (core::Result<void> updated = callbacks.update(seconds); !updated) {
            logger_->error("{}", updated.error().message());
            return 1;
        }
        callbacks.build_ui();
        ImGui::Render();
        const core::Extent2D extent = swapchain_.extent();
        callbacks.submit(scene_, static_cast<float>(extent.width) / static_cast<float>(extent.height));
        if (core::Result<void> rendered = render(*frame); !rendered) {
            logger_->error("frame failed: {}", rendered.error().message());
            return 1;
        }
        ++frames_;
    }
    if (core::Result<void> idle = gpu_->device.wait_idle(); !idle) {
        logger_->error("{}", idle.error().message());
        return 1;
    }
    return 0;
}

core::Result<void> App::render(rhi::SwapchainFrame frame) {
    render::RenderGraph& graph = *graph_;
    graph.reset();
    const render::TextureRef backbuffer = graph.import_texture(
        "backbuffer", frame.texture, {.before = rhi::ResourceState::Undefined, .after = rhi::ResourceState::Present});
    scene_.set_target(backbuffer);
    graph.add_pass("Scene", scene_);
    hud_.set_target(backbuffer);
    graph.add_pass("HUD", hud_);
    core::Result<rhi::CommandList> commands = graph.record();
    if (!commands) {
        return std::move(commands).error();
    }
    BYTEE_TRY(gpu_->device.present(swapchain_, std::move(*commands)));
    return {};
}

} // namespace bytee::samples
