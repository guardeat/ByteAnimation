#include "ppm.hpp"

#include <bytee/render/graph/render_graph.hpp>
#include <bytee/samples/offscreen.hpp>

#include <cstddef>
#include <vector>

namespace bytee::samples {

namespace rhi = render::rhi;

core::Result<void> render_to_ppm(rhi::Device& device, ScenePass& scene, const std::string& path) {
    constexpr core::Extent2D k_extent = k_screenshot_extent;
    core::Result<rhi::Texture> target =
        device.create_texture({.extent = {.width = k_extent.width, .height = k_extent.height},
                               .format = k_screenshot_format,
                               .usage = rhi::TextureUsage::ColorAttachment | rhi::TextureUsage::CopySrc,
                               .debug_name = "screenshot"});
    if (!target) {
        return std::move(target).error();
    }
    render::RenderGraph graph{device};
    scene.set_target(graph.import_texture(
        "target", *target, {.before = rhi::ResourceState::Undefined, .after = rhi::ResourceState::CopySrc}));
    graph.add_pass("Scene", scene);
    BYTEE_TRY(graph.execute());
    std::vector<std::byte> pixels(std::size_t{k_extent.width} * k_extent.height * 4);
    BYTEE_TRY(device.download(*target, pixels, {.before = rhi::ResourceState::CopySrc}));
    if (!write_ppm(path, k_extent.width, k_extent.height, pixels)) {
        return core::make_error(core::ErrorCode::InvalidArgument, "cannot write '{}'", path);
    }
    return {};
}

} // namespace bytee::samples
