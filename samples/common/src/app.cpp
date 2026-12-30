#include "to_native_window.hpp"

#include <bytee/samples/app.hpp>

#include <imgui.h>
#include <string>
#include <utility>

namespace bytee::samples {

namespace {

core::Extent2D to_extent(platform::Size size) noexcept {
    return {.width = size.width, .height = size.height};
}

} // namespace

std::unique_ptr<App> App::create(const AppDesc& desc, core::Logger& logger) {
    platform::Result<platform::Platform> platform = platform::Platform::create();
    if (!platform) {
        logger.error("{}", platform.error().message);
        return nullptr;
    }
    platform::Result<platform::Window> window = platform->create_window({.title = desc.title, .size = desc.size});
    if (!window) {
        logger.error("{}", window.error().message);
        return nullptr;
    }
    std::optional<Gpu> created_gpu = create_gpu(logger);
    if (!created_gpu) {
        return nullptr;
    }
    // Moved to the heap before anything points at its device: the app then takes it without moving the device.
    auto gpu = std::make_unique<Gpu>(*std::move(created_gpu));
    core::Result<gpu::Swapchain> swapchain =
        gpu->device.create_swapchain({.window = to_native_window(window->native_handle()),
                                      .extent = to_extent(window->framebuffer_size()),
                                      .frames_in_flight = desc.frames_in_flight});
    if (!swapchain) {
        logger.error("cannot create a swapchain: {}", swapchain.error().message());
        return nullptr;
    }
    auto ui = std::make_unique<ImGuiBridge>(); // first: the HUD pass builds its font texture from ImGui's context
    core::Result<render::Renderer> renderer = render::create_renderer(
        gpu->device, {.target_format = swapchain->format(), .frames_in_flight = desc.frames_in_flight});
    core::Result<ImGuiPass> hud = create_imgui_pass(gpu->device, swapchain->format(), desc.frames_in_flight);
    if (!renderer || !hud) {
        logger.error("cannot create the renderer: {}", (!renderer ? renderer.error() : hud.error()).message());
        return nullptr;
    }
    logger.info("{} on {} at {}x{}", desc.title, gpu->device.adapter().name, swapchain->extent().width,
                swapchain->extent().height);
    return std::make_unique<App>(Private{}, logger, *std::move(platform), *std::move(window), std::move(gpu),
                                 *std::move(swapchain), std::move(ui), *std::move(renderer), *std::move(hud));
}

App::App(Private, core::Logger& logger, platform::Platform platform, platform::Window window, std::unique_ptr<Gpu> gpu,
         gpu::Swapchain swapchain, std::unique_ptr<ImGuiBridge> ui, render::Renderer renderer, ImGuiPass hud)
    : logger_(&logger)
    , platform_(std::move(platform))
    , window_(std::move(window))
    , gpu_(std::move(gpu))
    , swapchain_(std::move(swapchain))
    , ui_(std::move(ui))
    , renderer_(std::move(renderer))
    , hud_(std::move(hud))
    , graph_(std::make_unique<gpu::graph::RenderGraph>(gpu_->device)) {}

App::~App() = default;

int App::run(const FrameCallbacks& callbacks, std::optional<std::uint64_t> max_frames) {
    platform::FrameClock clock;
    bool minimized = false;
    while (!window_.should_close() && (!max_frames || frames_ < *max_frames)) {
        if (minimized) {
            platform_.wait(); // sleep until something happens instead of spinning
        } else {
            platform_.poll();
        }
        const float seconds = clock.tick();
        begin_frame(seconds);

        swapchain_.resize(to_extent(window_.framebuffer_size())); // no-op unless the size changed
        core::Result<gpu::SwapchainFrame> image = swapchain_.acquire();
        if (!image) {
            logger_->error("acquire failed: {}", image.error().message());
            return 1;
        }
        minimized = !image->is_valid();
        if (minimized) {
            ImGui::EndFrame(); // nothing to draw the UI on
            continue;
        }
        if (core::Result<void> updated = callbacks.update(seconds); !updated) {
            logger_->error("{}", updated.error().message());
            return 1;
        }
        callbacks.build_ui();
        ImGui::Render();
        frame_.clear();
        const render::Camera camera = callbacks.show(frame_);
        if (core::Result<void> rendered = render(*image, camera); !rendered) {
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

void App::begin_frame(float seconds) {
    ui_->begin_frame(platform_, window_, seconds);
    input_.begin_frame();
    for (const platform::Event& event : platform_.events()) {
        if (!ui_->consumes(event)) {
            input_.apply(event);
        }
    }
}

core::Result<void> App::render(gpu::SwapchainFrame image, const render::Camera& camera) {
    gpu::graph::RenderGraph& graph = *graph_;
    graph.reset();
    const gpu::graph::TextureRef backbuffer = graph.import_texture(
        "backbuffer", image.texture, {.before = gpu::ResourceState::Undefined, .after = gpu::ResourceState::Present});
    BYTEE_TRY(renderer_.draw(graph, frame_, {.camera = camera, .target = backbuffer}));
    hud_.set_target(backbuffer);
    graph.add_pass("HUD", hud_);
    core::Result<gpu::CommandList> commands = graph.record();
    if (!commands) {
        return std::move(commands).error();
    }
    BYTEE_TRY(gpu_->device.present(swapchain_, std::move(*commands)));
    return {};
}

} // namespace bytee::samples
