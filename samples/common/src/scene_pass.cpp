#include "ground.frag.hpp"
#include "ground.vert.hpp"
#include "lines.frag.hpp"
#include "lines.vert.hpp"
#include "skinned.frag.hpp"
#include "skinned.vert.hpp"

#include <bytee/samples/scene_pass.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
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

core::Result<rhi::Buffer> upload_buffer(rhi::Device& device, uint64_t size, const char* name) {
    return device.create_buffer({.size = std::max<uint64_t>(size, 64),
                                 .usage = rhi::BufferUsage::Storage,
                                 .memory = rhi::MemoryLocation::Upload,
                                 .debug_name = name});
}

} // namespace

MeshData make_box(math::Vec3 half_extents) {
    MeshData mesh;
    // Four corners per face (flat shading comes from screen-space derivatives), two triangles each.
    const std::array<math::Vec3, 6> normals{math::Vec3{1, 0, 0},  math::Vec3{-1, 0, 0}, math::Vec3{0, 1, 0},
                                            math::Vec3{0, -1, 0}, math::Vec3{0, 0, 1},  math::Vec3{0, 0, -1}};
    for (const math::Vec3 normal : normals) {
        const math::Vec3 u = math::perpendicular(normal);
        const math::Vec3 v = math::cross(normal, u);
        const auto base = static_cast<uint32_t>(mesh.vertices.size());
        for (const auto [a, b] : std::array<std::pair<float, float>, 4>{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}) {
            const math::Vec3 corner = normal + u * a + v * b;
            mesh.vertices.push_back({.position = corner * half_extents, .weights = {1, 0, 0, 0}});
        }
        for (const uint32_t index : {0u, 1u, 2u, 0u, 2u, 3u}) {
            mesh.indices.push_back(base + index);
        }
    }
    return mesh;
}

MeshData make_sphere(float radius, uint32_t rings, uint32_t segments) {
    MeshData mesh;
    for (uint32_t ring = 0; ring <= rings; ++ring) {
        const float polar = std::numbers::pi_v<float> * static_cast<float>(ring) / static_cast<float>(rings);
        for (uint32_t segment = 0; segment <= segments; ++segment) {
            const float azimuth =
                2.0f * std::numbers::pi_v<float> * static_cast<float>(segment) / static_cast<float>(segments);
            const math::Vec3 direction{std::sin(polar) * std::cos(azimuth), std::cos(polar),
                                       std::sin(polar) * std::sin(azimuth)};
            mesh.vertices.push_back({.position = direction * radius, .weights = {1, 0, 0, 0}});
        }
    }
    const uint32_t row = segments + 1;
    for (uint32_t ring = 0; ring < rings; ++ring) {
        for (uint32_t segment = 0; segment < segments; ++segment) {
            const uint32_t a = ring * row + segment;
            const uint32_t b = a + row;
            for (const uint32_t index : {a, a + 1, b, a + 1, b + 1, b}) { // counter-clockwise from outside, as boxes
                mesh.indices.push_back(index);
            }
        }
    }
    return mesh;
}

core::Result<ScenePass> create_scene_pass(rhi::Device& device, rhi::Format color_format, uint32_t frames_in_flight,
                                          const ScenePassLimits& limits) {
    ScenePass pass;
    pass.device_ = &device;
    pass.limits_ = limits;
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
    // Lines draw over everything (no depth test): skeletons stay visible inside their meshes.
    core::Result<rhi::GraphicsPipeline> lines = device.create_graphics_pipeline({
        .vertex = {.spirv = shaders::lines_vert},
        .fragment = {.spirv = shaders::lines_frag},
        .color_formats = color_formats,
        .depth_format = k_depth_format,
        .topology = rhi::PrimitiveTopology::LineList,
        .blend = rhi::BlendMode::AlphaBlend,
        .debug_name = "lines",
    });
    if (!skinned || !ground || !lines) {
        return !skinned ? skinned.error() : (!ground ? ground.error() : lines.error());
    }
    pass.skinned_pipeline_ = std::move(*skinned);
    pass.ground_pipeline_ = std::move(*ground);
    pass.line_pipeline_ = std::move(*lines);

    pass.frames_.resize(frames_in_flight);
    for (ScenePass::FrameBuffers& frame : pass.frames_) {
        core::Result<rhi::Buffer> joints =
            upload_buffer(device, uint64_t{limits.joint_matrices} * sizeof(math::Mat4), "joint matrices");
        core::Result<rhi::Buffer> line_buffer =
            upload_buffer(device, uint64_t{limits.line_vertices} * sizeof(LineVertex), "lines");
        if (!joints || !line_buffer) {
            return !joints ? joints.error() : line_buffer.error();
        }
        frame.joints = std::move(*joints);
        frame.lines = std::move(*line_buffer);
    }
    pass.draws_.reserve(limits.draws);
    pass.joint_matrices_.reserve(limits.joint_matrices);
    pass.lines_.reserve(limits.line_vertices);
    return pass;
}

core::Result<MeshId> ScenePass::add_mesh(std::span<const SkinnedVertex> vertices, std::span<const uint32_t> indices) {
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
    meshes_.push_back({.vertices = std::move(*vertex_buffer),
                       .indices = std::move(*index_buffer),
                       .index_count = static_cast<uint32_t>(indices.size())});
    return MeshId{static_cast<uint32_t>(meshes_.size() - 1)};
}

void ScenePass::begin_frame(const SceneView& view) noexcept {
    view_ = view;
    draws_.clear();
    joint_matrices_.clear();
    lines_.clear();
}

void ScenePass::draw(MeshId mesh, std::span<const math::Mat4> joint_matrices, math::Vec4 albedo) {
    if (mesh.value >= meshes_.size() || draws_.size() >= limits_.draws ||
        joint_matrices_.size() + joint_matrices.size() > limits_.joint_matrices) {
        return;
    }
    draws_.push_back({.mesh = mesh, .first_joint = static_cast<uint32_t>(joint_matrices_.size()), .albedo = albedo});
    joint_matrices_.insert(joint_matrices_.end(), joint_matrices.begin(), joint_matrices.end());
}

void ScenePass::draw_lines(std::span<const LineVertex> lines) {
    const std::size_t room = limits_.line_vertices - lines_.size();
    const std::span<const LineVertex> kept = lines.first(std::min(lines.size(), room) & ~std::size_t{1}); // pairs
    lines_.insert(lines_.end(), kept.begin(), kept.end());
}

void ScenePass::setup(render::PassBuilder& builder) {
    const core::Extent3D extent = builder.desc(target_).extent;
    depth_ = builder.create_texture("depth", {.extent = extent, .format = k_depth_format});
    builder.color_attachment({.texture = target_, .clear = k_sky});
    builder.depth_attachment({.texture = depth_, .store = rhi::StoreOp::DontCare});
}

void ScenePass::execute(render::PassContext& context) {
    const FrameBuffers& frame = frames_[frame_index_];
    frame_index_ = (frame_index_ + 1) % static_cast<uint32_t>(frames_.size());

    PushConstants constants{
        .view_projection = view_.view_projection,
        .camera_position = math::extend(view_.camera_position, view_.cell_size),
    };
    rhi::CommandList& commands = context.commands();
    commands.bind_pipeline(ground_pipeline_);
    commands.push_constants(constants);
    commands.draw(6);

    if (!draws_.empty() && device_->write(frame.joints, 0, std::as_bytes(std::span{joint_matrices_}))) {
        const uint64_t joints = device_->info(frame.joints).device_address;
        commands.bind_pipeline(skinned_pipeline_);
        for (const Draw& draw : draws_) {
            const Mesh& mesh = meshes_[draw.mesh.value];
            constants.albedo = draw.albedo;
            constants.vertices = device_->info(mesh.vertices).device_address;
            constants.joints = joints + uint64_t{draw.first_joint} * sizeof(math::Mat4);
            commands.push_constants(constants);
            commands.bind_index_buffer(mesh.indices, 0, rhi::IndexType::Uint32);
            commands.draw_indexed(mesh.index_count);
        }
    }

    if (!lines_.empty() && device_->write(frame.lines, 0, std::as_bytes(std::span{lines_}))) {
        constants.vertices = device_->info(frame.lines).device_address;
        commands.bind_pipeline(line_pipeline_);
        commands.push_constants(constants);
        commands.draw(static_cast<uint32_t>(lines_.size()));
    }
}

} // namespace bytee::samples
