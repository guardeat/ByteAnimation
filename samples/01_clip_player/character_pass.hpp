#pragma once

// Draws the ground, the skinned character (GPU linear blend skinning) and its skeleton as lines on top.
//
// Joint matrices and skeleton lines change every frame: they are written into host-visible buffers, one per frame in
// flight (the swapchain's throttling keeps the GPU from reading one while it is rewritten), and read by the shaders
// through their device addresses. The mesh itself is uploaded once per character.

#include "character_model.hpp"

#include <bytee/core/result.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/render/graph/render_graph.hpp>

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

struct CharacterView {
    math::Mat4 view_projection;
    math::Vec3 camera_position;
    float cell_size = 1.0f; // ground checker size (scales with the model)
};

class CharacterPass {
private:
    struct FrameBuffers {
        render::rhi::Buffer joints;
        render::rhi::Buffer lines;
    };

    render::rhi::Device* device_ = nullptr;
    render::rhi::GraphicsPipeline skinned_pipeline_;
    render::rhi::GraphicsPipeline ground_pipeline_;
    render::rhi::GraphicsPipeline line_pipeline_;
    render::rhi::Buffer vertices_;
    render::rhi::Buffer indices_;
    uint32_t index_count_ = 0;
    uint32_t joint_capacity_ = 0;
    uint32_t line_capacity_ = 0;
    std::vector<FrameBuffers> frames_; // ring, one per frame in flight
    uint32_t frame_index_ = 0;

    render::TextureRef target_;
    render::TextureRef depth_;
    CharacterView view_;
    std::span<const math::Mat4> joint_matrices_;
    std::span<const LineVertex> lines_;
    bool show_mesh_ = true;

public:
    static constexpr uint32_t k_marker_vertices = 16; // line vertices beyond the skeleton's bones
    static constexpr render::rhi::ClearColor k_sky{0.55f, 0.72f, 0.92f, 1.0f}; // linear; matches scene.glsl

    // Uploads the character's mesh and sizes the per-frame buffers. The GPU must be idle (Device::wait_idle) when
    // replacing a character.
    [[nodiscard]] core::Result<void> set_character(const CharacterModel& model);

    void set_target(render::TextureRef target) noexcept { target_ = target; }
    void set_view(const CharacterView& view) noexcept { view_ = view; }
    // `joint_matrices`: model[joint] * inverse_bind[joint] per skin joint. Both spans must stay valid until the graph
    // has recorded; an empty `lines` hides the skeleton.
    void set_frame(std::span<const math::Mat4> joint_matrices, std::span<const LineVertex> lines,
                   bool show_mesh) noexcept {
        joint_matrices_ = joint_matrices;
        lines_ = lines;
        show_mesh_ = show_mesh;
    }

    void setup(render::PassBuilder& builder);
    void execute(render::PassContext& context);

private:
    friend core::Result<CharacterPass>
    create_character_pass(render::rhi::Device& device, render::rhi::Format color_format, uint32_t frames_in_flight);

    CharacterPass() noexcept = default;
};

[[nodiscard]] core::Result<CharacterPass>
create_character_pass(render::rhi::Device& device, render::rhi::Format color_format, uint32_t frames_in_flight);

} // namespace bytee::samples
