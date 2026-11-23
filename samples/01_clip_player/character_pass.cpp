#include "character_pass.hpp"

#include "ground.frag.hpp"
#include "ground.vert.hpp"
#include "lines.frag.hpp"
#include "lines.vert.hpp"
#include "skinned.frag.hpp"
#include "skinned.vert.hpp"

#include <algorithm>
#include <array>
#include <utility>

namespace bytee::samples {

namespace rhi = render::rhi;

namespace {

constexpr rhi::Format k_depth_format = rhi::Format::D32Float;

// Matches PushConstants in shaders/scene.glsl.
struct PushConstants {
    math::Mat4 view_projection;
    math::Vec4 camera_position; // w: ground cell size
    math::Vec4 albedo;
    uint64_t vertices = 0;
    uint64_t joints = 0;
};
static_assert(sizeof(PushConstants) == 112);

constexpr math::Vec4 k_clay{0.80f, 0.62f, 0.48f, 1.0f}; // linear

} // namespace

core::Result<CharacterPass> create_character_pass(rhi::Device& device, rhi::Format color_format,
                                                  uint32_t frames_in_flight) {
    CharacterPass pass;
    pass.device_ = &device;
    const std::array color_formats{color_format};

    core::Result<rhi::GraphicsPipeline> skinned = device.create_graphics_pipeline({
        .vertex = {.spirv = shaders::skinned_vert},
        .fragment = {.spirv = shaders::skinned_frag},
        .color_formats = color_formats,
        .depth_format = k_depth_format,
        .depth = {.test = true, .write = true},
        .debug_name = "skinned mesh",
    });
    core::Result<rhi::GraphicsPipeline> ground = device.create_graphics_pipeline({
        .vertex = {.spirv = shaders::ground_vert},
        .fragment = {.spirv = shaders::ground_frag},
        .color_formats = color_formats,
        .depth_format = k_depth_format,
        .depth = {.test = true, .write = true},
        .debug_name = "ground",
    });
    // The skeleton draws over everything (no depth test), so it stays visible inside the mesh.
    core::Result<rhi::GraphicsPipeline> lines = device.create_graphics_pipeline({
        .vertex = {.spirv = shaders::lines_vert},
        .fragment = {.spirv = shaders::lines_frag},
        .color_formats = color_formats,
        .depth_format = k_depth_format,
        .topology = rhi::PrimitiveTopology::LineList,
        .blend = rhi::BlendMode::AlphaBlend,
        .debug_name = "skeleton lines",
    });
    if (!skinned || !ground || !lines) {
        return !skinned ? skinned.error() : (!ground ? ground.error() : lines.error());
    }
    pass.skinned_pipeline_ = std::move(*skinned);
    pass.ground_pipeline_ = std::move(*ground);
    pass.line_pipeline_ = std::move(*lines);
    pass.frames_.resize(frames_in_flight);
    return pass;
}

core::Result<void> CharacterPass::set_character(const CharacterModel& model) {
    const std::span<const SkinnedVertex> vertices = model.vertices;
    const std::span<const uint32_t> indices = model.indices;
    core::Result<rhi::Buffer> vertex_buffer =
        device_->create_buffer({.size = vertices.size_bytes(),
                                .usage = rhi::BufferUsage::Storage | rhi::BufferUsage::CopyDst,
                                .debug_name = "skinned vertices"});
    core::Result<rhi::Buffer> index_buffer =
        device_->create_buffer({.size = indices.size_bytes(),
                                .usage = rhi::BufferUsage::Index | rhi::BufferUsage::CopyDst,
                                .debug_name = "skinned indices"});
    if (!vertex_buffer || !index_buffer) {
        return !vertex_buffer ? vertex_buffer.error() : index_buffer.error();
    }
    BYTEE_TRY(device_->upload(*vertex_buffer, 0, std::as_bytes(vertices)));
    BYTEE_TRY(device_->upload(*index_buffer, 0, std::as_bytes(indices)));
    vertices_ = std::move(*vertex_buffer);
    indices_ = std::move(*index_buffer);
    index_count_ = static_cast<uint32_t>(indices.size());

    joint_capacity_ = static_cast<uint32_t>(model.asset.skins[0].joints.size());
    // Two vertices per bone, plus a few markers (e.g. a look-at target).
    line_capacity_ = 2 * static_cast<uint32_t>(model.asset.skeleton.joint_count()) + k_marker_vertices;
    for (FrameBuffers& frame : frames_) {
        core::Result<rhi::Buffer> joints =
            device_->create_buffer({.size = uint64_t{joint_capacity_} * sizeof(math::Mat4),
                                    .usage = rhi::BufferUsage::Storage,
                                    .memory = rhi::MemoryLocation::Upload,
                                    .debug_name = "joint matrices"});
        core::Result<rhi::Buffer> lines =
            device_->create_buffer({.size = uint64_t{std::max(line_capacity_, 2u)} * sizeof(LineVertex),
                                    .usage = rhi::BufferUsage::Storage,
                                    .memory = rhi::MemoryLocation::Upload,
                                    .debug_name = "skeleton lines"});
        if (!joints || !lines) {
            return !joints ? joints.error() : lines.error();
        }
        frame.joints = std::move(*joints);
        frame.lines = std::move(*lines);
    }
    return {};
}

void CharacterPass::setup(render::PassBuilder& builder) {
    const core::Extent3D extent = builder.desc(target_).extent;
    depth_ = builder.create_texture("depth", {.extent = extent, .format = k_depth_format});
    builder.color_attachment({.texture = target_, .clear = k_sky});
    builder.depth_attachment({.texture = depth_, .store = rhi::StoreOp::DontCare});
}

void CharacterPass::execute(render::PassContext& context) {
    const FrameBuffers& frame = frames_[frame_index_];
    frame_index_ = (frame_index_ + 1) % static_cast<uint32_t>(frames_.size());

    PushConstants constants{
        .view_projection = view_.view_projection,
        .camera_position = math::extend(view_.camera_position, view_.cell_size),
        .albedo = k_clay,
    };
    rhi::CommandList& commands = context.commands();
    commands.bind_pipeline(ground_pipeline_);
    commands.push_constants(constants);
    commands.draw(6);

    const std::span<const math::Mat4> joints =
        joint_matrices_.first(std::min<std::size_t>(joint_matrices_.size(), joint_capacity_));
    if (show_mesh_ && index_count_ > 0 && joints.size() == joint_capacity_ &&
        device_->write(frame.joints, 0, std::as_bytes(joints))) {
        constants.vertices = device_->info(vertices_).device_address;
        constants.joints = device_->info(frame.joints).device_address;
        commands.bind_pipeline(skinned_pipeline_);
        commands.push_constants(constants);
        commands.bind_index_buffer(indices_, 0, rhi::IndexType::Uint32);
        commands.draw_indexed(index_count_);
    }

    const std::span<const LineVertex> lines = lines_.first(std::min<std::size_t>(lines_.size(), line_capacity_));
    if (!lines.empty() && device_->write(frame.lines, 0, std::as_bytes(lines))) {
        constants.vertices = device_->info(frame.lines).device_address;
        commands.bind_pipeline(line_pipeline_);
        commands.push_constants(constants);
        commands.draw(static_cast<uint32_t>(lines.size()));
    }
}

} // namespace bytee::samples
