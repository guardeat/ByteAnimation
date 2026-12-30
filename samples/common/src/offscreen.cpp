#include "ppm.hpp"

#include <bytee/gpu/graph/render_graph.hpp>
#include <bytee/samples/offscreen.hpp>

#include <cstddef>
#include <vector>

namespace bytee::samples {

core::Result<void> render_to_ppm(gpu::Device& device, ScenePass& scene, const std::string& path) {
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
    scene.set_target(graph.import_texture(
        "target", *target, {.before = gpu::ResourceState::Undefined, .after = gpu::ResourceState::CopySrc}));
    graph.add_pass("Scene", scene);
    BYTEE_TRY(graph.execute());
    std::vector<std::byte> pixels(std::size_t{k_extent.width} * k_extent.height * 4);
    BYTEE_TRY(device.download(*target, pixels, {.before = gpu::ResourceState::CopySrc}));
    if (!write_ppm(path, k_extent.width, k_extent.height, pixels)) {
        return core::make_error(core::ErrorCode::InvalidArgument, "cannot write '{}'", path);
    }
    return {};
}

} // namespace bytee::samples
