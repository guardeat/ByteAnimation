#pragma once

// Renders a frame into an image without a window, and writes it as a PPM file (screenshots for automated
// visual checks).

#include <bytee/core/log.hpp>
#include <bytee/core/result.hpp>
#include <bytee/core/types.hpp>
#include <bytee/gpu/device.hpp>
#include <bytee/render/renderer.hpp>

#include <optional>
#include <string>

namespace bytee::samples {

inline constexpr core::Extent2D k_screenshot_extent{.width = 1280, .height = 800};
inline constexpr gpu::Format k_screenshot_format = gpu::Format::RGBA8Srgb;

// A renderer that draws into k_screenshot_format; failures are logged. `device` must outlive it and stay where it is.
[[nodiscard]] std::optional<render::Renderer> create_offscreen_renderer(gpu::Device& device, core::Logger& logger);

[[nodiscard]] core::Result<void> render_to_ppm(gpu::Device& device, render::Renderer& renderer,
                                               const render::Frame& frame, const render::Camera& camera,
                                               const std::string& path);

} // namespace bytee::samples
