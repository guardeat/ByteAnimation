#pragma once

// The Vulkan instance and device, shared by the windowed and the headless paths.

#include <bytee/core/log.hpp>
#include <bytee/render/rhi/device.hpp>
#include <bytee/render/rhi/instance.hpp>

#include <optional>

namespace bytee::samples {

// The members are destroyed in reverse order: the device before its instance, as ByteRender requires.
struct Gpu {
    render::rhi::Instance instance;
    render::rhi::Device device;
};

// Failures are logged. `logger` must outlive the Gpu.
[[nodiscard]] std::optional<Gpu> create_gpu(core::Logger& logger);

} // namespace bytee::samples
