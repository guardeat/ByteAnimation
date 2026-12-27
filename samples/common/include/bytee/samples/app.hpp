#pragma once

// App: what every windowed sample needs — a window, the GPU, a swapchain, Dear ImGui, the scene and HUD passes, a
// render graph — and its frame loop. A sample supplies what happens in a frame:
//
//   std::unique_ptr<App> app = App::create({.title = "Fox Hunt"}, logger);
//   return app->run({.update = [&](float seconds) -> core::Result<void> { game.update(app->input(), seconds); return
//   {}; },
//                    .build_ui = [&] { build_hud(game); },
//                    .submit = [&](ScenePass& scene, float aspect) { game.submit(scene, aspect); }},
//                   options.max_frames);

#include "imgui_bridge.hpp"
#include "imgui_pass.hpp"

#include <bytee/core/log.hpp>
#include <bytee/platform/bytee_platform.hpp>
#include <bytee/render/graph/render_graph.hpp>
#include <bytee/samples/gpu.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>

namespace bytee::samples {

struct AppDesc {
    std::string_view title;
    platform::Size size{.width = 1280, .height = 800}; // points
    std::uint32_t frames_in_flight = 2;
};

// What a sample does in a frame, in this order.
struct FrameCallbacks {
    // Advances the simulation (seconds since the last frame); an error stops the app (it is logged, run returns 1).
    std::function<core::Result<void>(float seconds)> update;
    std::function<void()> build_ui;                             // ImGui calls (between NewFrame and Render)
    std::function<void(ScenePass& scene, float aspect)> submit; // this frame's draws (aspect: width / height)
};

class App {
private:
    struct Private {}; // only create() constructs apps

    core::Logger* logger_;
    platform::Platform platform_;
    platform::Window window_;
    platform::Input input_;    // what the UI does not take
    std::unique_ptr<Gpu> gpu_; // on the heap: the swapchain and the passes keep pointers to its device
    render::rhi::Swapchain swapchain_;
    std::unique_ptr<ImGuiBridge> ui_;
    ScenePass scene_;
    ImGuiPass hud_;
    std::unique_ptr<render::RenderGraph> graph_;
    std::uint64_t frames_ = 0;

public:
    // Opens the window and creates everything; failures are logged (null). `logger` must outlive the app.
    [[nodiscard]] static std::unique_ptr<App> create(const AppDesc& desc, core::Logger& logger);

    App(Private, core::Logger& logger, platform::Platform platform, platform::Window window, std::unique_ptr<Gpu> gpu,
        render::rhi::Swapchain swapchain, std::unique_ptr<ImGuiBridge> ui, ScenePass scene, ImGuiPass hud);
    App(const App&) = delete;
    App& operator=(const App&) = delete;
    ~App();

    // Runs frames until the window closes or `max_frames` frames were presented; the GPU is idle when it returns.
    // Returns the process exit code (failures are logged).
    [[nodiscard]] int run(const FrameCallbacks& callbacks, std::optional<std::uint64_t> max_frames = std::nullopt);

    [[nodiscard]] ScenePass& scene() noexcept { return scene_; }
    [[nodiscard]] render::rhi::Device& device() noexcept { return gpu_->device; }
    [[nodiscard]] platform::Window& window() noexcept { return window_; }
    // This frame's keyboard and mouse, without what went to the UI (typing into it, clicking its widgets).
    [[nodiscard]] const platform::Input& input() const noexcept { return input_; }
    [[nodiscard]] std::uint64_t frames() const noexcept { return frames_; }

private:
    // Starts the frame's UI and reads its input.
    void begin_frame(float seconds);
    [[nodiscard]] core::Result<void> render(render::rhi::SwapchainFrame frame);
};

} // namespace bytee::samples
