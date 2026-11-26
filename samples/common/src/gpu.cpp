#include <bytee/render/rhi/instance_factory.hpp>
#include <bytee/samples/gpu.hpp>

#include <utility>

namespace bytee::samples {

namespace rhi = render::rhi;

std::optional<Gpu> create_gpu(core::Logger& logger) {
    const rhi::InstanceFactory factory{logger};
    core::Result<rhi::Instance> instance =
        factory.create_instance({.app_name = "01_clip_player", .enable_validation = true});
    if (!instance) {
        logger.error("cannot create an instance: {}", instance.error().message());
        return std::nullopt;
    }
    core::Result<rhi::Device> device = instance->create_device({.debug_name = "Clip Player Device"});
    if (!device) {
        logger.error("cannot create a device: {}", device.error().message());
        return std::nullopt;
    }
    return Gpu{.instance = *std::move(instance), .device = *std::move(device)};
}

} // namespace bytee::samples
