#include <bytee/gpu/instance_factory.hpp>
#include <bytee/samples/gpu.hpp>

#include <utility>

namespace bytee::samples {

std::optional<Gpu> create_gpu(core::Logger& logger) {
    const gpu::InstanceFactory factory{logger};
    core::Result<gpu::Instance> instance =
        factory.create_instance({.app_name = "01_clip_player", .enable_validation = true});
    if (!instance) {
        logger.error("cannot create an instance: {}", instance.error().message());
        return std::nullopt;
    }
    core::Result<gpu::Device> device = instance->create_device({.debug_name = "Clip Player Device"});
    if (!device) {
        logger.error("cannot create a device: {}", device.error().message());
        return std::nullopt;
    }
    return Gpu{.instance = *std::move(instance), .device = *std::move(device)};
}

} // namespace bytee::samples
