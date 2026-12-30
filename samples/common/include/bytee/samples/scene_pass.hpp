#pragma once

// Draws a scene: a checkered ground, any number of skinned meshes (GPU linear blend skinning) and lines on top.
//
//   const MeshId fox = *scene.add_mesh(model.vertices, model.indices);
//   const MeshId box = *scene.add_mesh(make_box(...));   // rigid props are one-joint skins
//   // every frame:
//   scene.begin_frame(view);
//   scene.draw(fox, fox_joint_matrices, k_orange);
//   scene.draw_lines(tracers);
//   graph.add_pass("Scene", scene);
//
// Draw data is copied when submitted, into buffers sized once by ScenePassLimits; the copies are written into
// host-visible buffers, one per frame in flight (the swapchain's throttling keeps the GPU from reading one while it is
// rewritten), and read by the shaders through their device addresses. Meshes are uploaded once.

#include <bytee/core/result.hpp>
#include <bytee/gpu/graph/render_graph.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/samples/character_model.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace bytee::samples {

// Matches LineVertex in shaders/scene.glsl (scalar layout, 28 bytes).
struct LineVertex {
    math::Vec3 position; // world space
    math::Vec4 color;    // linear RGB, alpha
};
static_assert(sizeof(LineVertex) == 28);

struct SceneView {
    math::Mat4 view_projection;
    math::Vec3 camera_position;
    float cell_size = 1.0f; // ground checker size (also scales the fog)
};

// A mesh added to a ScenePass.
struct MeshId {
    std::uint32_t value = 0;
    friend bool operator==(MeshId, MeshId) = default;
};

// A mesh in a skinned layout: rigid meshes bind every vertex to joint 0 with weight 1.
struct MeshData {
    std::vector<SkinnedVertex> vertices;
    std::vector<std::uint32_t> indices; // triangle list
};

// An axis-aligned box around the origin, rigid (joint 0).
[[nodiscard]] MeshData make_box(math::Vec3 half_extents);
// A sphere around the origin, rigid (joint 0): `rings` bands of `segments` quads (faceted, so its spin shows).
[[nodiscard]] MeshData make_sphere(float radius, std::uint32_t rings = 8, std::uint32_t segments = 12);

struct ScenePassLimits {
    std::uint32_t joint_matrices = 8192; // per frame, all draws together
    std::uint32_t line_vertices = 16384; // per frame
    std::uint32_t draws = 256;           // per frame
};

class ScenePass {
private:
    struct Mesh {
        gpu::Buffer vertices;
        gpu::Buffer indices;
        std::uint32_t index_count = 0;
    };
    struct Draw {
        MeshId mesh;
        std::uint32_t first_joint = 0; // into the frame's joint matrices
        math::Vec4 albedo;
    };
    struct FrameBuffers {
        gpu::Buffer joints;
        gpu::Buffer lines;
    };

    gpu::Device* device_ = nullptr;
    gpu::GraphicsPipeline skinned_pipeline_;
    gpu::GraphicsPipeline ground_pipeline_;
    gpu::GraphicsPipeline line_pipeline_;
    ScenePassLimits limits_;
    std::vector<Mesh> meshes_;
    std::vector<FrameBuffers> frames_; // ring, one per frame in flight
    std::uint32_t frame_index_ = 0;

    gpu::graph::TextureRef target_;
    gpu::graph::TextureRef depth_;
    SceneView view_;
    std::vector<Draw> draws_;                // this frame's
    std::vector<math::Mat4> joint_matrices_; // this frame's, every draw's matrices in order
    std::vector<LineVertex> lines_;          // this frame's

public:
    static constexpr gpu::ClearColor k_sky{0.55f, 0.72f, 0.92f, 1.0f}; // linear; matches scene.glsl

    // Uploads a mesh (kept until clear_meshes). Its joint indices must be below the joint count of every draw of it.
    [[nodiscard]] core::Result<MeshId> add_mesh(std::span<const SkinnedVertex> vertices,
                                                std::span<const std::uint32_t> indices);
    [[nodiscard]] core::Result<MeshId> add_mesh(const MeshData& mesh) { return add_mesh(mesh.vertices, mesh.indices); }
    // Drops every mesh; the GPU must be idle (Device::wait_idle).
    void clear_meshes() noexcept { meshes_.clear(); }

    void set_target(gpu::graph::TextureRef target) noexcept { target_ = target; }

    // Starts a frame: forgets the previous frame's draws.
    void begin_frame(const SceneView& view) noexcept;
    // Draws `mesh` skinned by `joint_matrices` (model[joint] * inverse_bind[joint] in world space, per skin joint),
    // copied. Draws beyond the limits are dropped.
    void draw(MeshId mesh, std::span<const math::Mat4> joint_matrices, math::Vec4 albedo);
    // Lines (vertex pairs), drawn over everything; copied.
    void draw_lines(std::span<const LineVertex> lines);

    void setup(gpu::graph::PassBuilder& builder);
    void execute(gpu::graph::PassContext& context);

private:
    friend core::Result<ScenePass> create_scene_pass(gpu::Device& device, gpu::Format color_format,
                                                     std::uint32_t frames_in_flight, const ScenePassLimits& limits);

    ScenePass() noexcept = default;
};

[[nodiscard]] core::Result<ScenePass> create_scene_pass(gpu::Device& device, gpu::Format color_format,
                                                        std::uint32_t frames_in_flight,
                                                        const ScenePassLimits& limits = {});

} // namespace bytee::samples
