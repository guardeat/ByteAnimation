#include "screenshot.hpp"

#include "ppm.hpp"

#include <bytee/render/graph/render_graph.hpp>
#include <bytee/samples/gpu.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace bytee::samples {

namespace rhi = render::rhi;

int render_screenshot(const Player& player, const std::string& output, core::Logger& logger) {
    constexpr core::Extent2D k_extent{.width = 1280, .height = 800};
    constexpr rhi::Format k_format = rhi::Format::RGBA8Srgb;
    std::optional<Gpu> gpu = create_gpu(logger);
    if (!gpu) {
        return 1;
    }
    rhi::Device& device = gpu->device;
    core::Result<ScenePass> scene = create_scene_pass(device, k_format, 1);
    core::Result<rhi::Texture> target =
        device.create_texture({.extent = {.width = k_extent.width, .height = k_extent.height},
                               .format = k_format,
                               .usage = rhi::TextureUsage::ColorAttachment | rhi::TextureUsage::CopySrc,
                               .debug_name = "screenshot"});
    if (!scene || !target) {
        logger.error("cannot create the pass: {}", (!scene ? scene.error() : target.error()).message());
        return 1;
    }
    const core::Result<MeshId> mesh = scene->add_mesh(player.model().vertices, player.model().indices);
    if (!mesh) {
        logger.error("cannot upload '{}': {}", player.model().name, mesh.error().message());
        return 1;
    }
    const float aspect = static_cast<float>(k_extent.width) / static_cast<float>(k_extent.height);
    OrbitCamera camera;
    camera.frame(player.center(), player.size());
    show_player(*scene, *mesh, player, camera, aspect);

    render::RenderGraph graph{device};
    scene->set_target(graph.import_texture(
        "target", *target, {.before = rhi::ResourceState::Undefined, .after = rhi::ResourceState::CopySrc}));
    graph.add_pass("Scene", *scene);
    if (core::Result<rhi::SyncPoint> executed = graph.execute(); !executed) {
        logger.error("rendering failed: {}", executed.error().message());
        return 1;
    }
    std::vector<std::byte> pixels(std::size_t{k_extent.width} * k_extent.height * 4);
    if (core::Result<void> downloaded = device.download(*target, pixels, {.before = rhi::ResourceState::CopySrc});
        !downloaded) {
        logger.error("readback failed: {}", downloaded.error().message());
        return 1;
    }
    if (!write_ppm(output, k_extent.width, k_extent.height, pixels)) {
        logger.error("cannot write '{}'", output);
        return 1;
    }
    logger.info("rendered '{}' at {:.3f} s -> {}", player.model().name, static_cast<double>(player.time()), output);
    return 0;
}

} // namespace bytee::samples
