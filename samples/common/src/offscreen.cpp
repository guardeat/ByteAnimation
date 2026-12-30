#include "ppm.hpp"

#include <bytee/gpu/graph/render_graph.hpp>
#include <bytee/samples/offscreen.hpp>

#include <cstddef>
#include <utility>
#include <vector>

namespace bytee::samples {

std::optional<render::Renderer> create_offscreen_renderer(gpu::Device& device, core::Logger& logger) {
    core::Result<render::Renderer> renderer =
        render::create_renderer(device, {.target_format = k_screenshot_format, .frames_in_flight = 1});
    if (!renderer) {
        logger.error("cannot create the renderer: {}", renderer.error().message());
        return std::nullopt;
    }
    return *std::move(renderer);
}

core::Result<void> render_to_ppm(gpu::Device& device, render::Renderer& renderer, const render::Frame& frame,
                                 const render::Camera& camera, const std::string& path) {
    constexpr core::Extent2D k_extent = k_screenshot_extent;
    core::Result<gpu::Texture> target =
        device.create_texture({.extent = {.width = k_extent.width, .height = k_extent.height},
                               .format = k_screenshot_format,
                               .usage = gpu::TextureUsage::ColorAttachment | gpu::TextureUsage::CopySrc,
                               .debug_name = "screenshot"});
    if (!target) {
        return std::move(target).error();
    }
    gpu::graph::RenderGraph graph{device};
    const gpu::graph::TextureRef target_ref = graph.import_texture(
        "target", *target, {.before = gpu::ResourceState::Undefined, .after = gpu::ResourceState::CopySrc});
    BYTEE_TRY(renderer.draw(graph, frame, {.camera = camera, .target = target_ref}));
    BYTEE_TRY(graph.execute());
    std::vector<std::byte> pixels(std::size_t{k_extent.width} * k_extent.height * 4);
    BYTEE_TRY(device.download(*target, pixels, {.before = gpu::ResourceState::CopySrc}));
    if (!write_ppm(path, k_extent.width, k_extent.height, pixels)) {
        return core::make_error(core::ErrorCode::InvalidArgument, "cannot write '{}'", path);
    }
    return {};
}

} // namespace bytee::samples
