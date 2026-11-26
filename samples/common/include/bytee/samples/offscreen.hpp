#pragma once

// Renders a filled ScenePass into an image without a window, and writes it as a PPM file (screenshots for automated
// visual checks).

#include <bytee/core/result.hpp>
#include <bytee/core/types.hpp>
#include <bytee/render/rhi/device.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <string>

namespace bytee::samples {

inline constexpr core::Extent2D k_screenshot_extent{.width = 1280, .height = 800};
inline constexpr render::rhi::Format k_screenshot_format = render::rhi::Format::RGBA8Srgb;

// `scene` was created for k_screenshot_format with one frame in flight and has this frame's draws.
[[nodiscard]] core::Result<void> render_to_ppm(render::rhi::Device& device, ScenePass& scene, const std::string& path);

} // namespace bytee::samples
