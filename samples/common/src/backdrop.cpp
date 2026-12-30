#include <bytee/render/mesh.hpp>
#include <bytee/samples/backdrop.hpp>
#include <bytee/samples/upload.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace bytee::samples {

namespace {

constexpr float k_half_cells = 200.0f; // from the middle of the ground to its edge

anim::Result<render::TextureId> add_checker(render::Assets& assets) {
    constexpr std::uint32_t k_size = 64;
    std::array<std::array<std::uint8_t, 4>, std::size_t{k_size} * k_size> pixels{};
    for (std::uint32_t y = 0; y < k_size; ++y) {
        for (std::uint32_t x = 0; x < k_size; ++x) {
            const bool light = (x < k_size / 2) == (y < k_size / 2);
            const std::uint8_t value = light ? 255 : 225;
            pixels[std::size_t{y} * k_size + x] = {value, value, value, 255};
        }
    }
    return uploaded(
        assets.add_texture(
            {.width = k_size, .height = k_size, .pixels = std::as_bytes(std::span{pixels}), .debug_name = "checker"}),
        "the checker texture");
}

} // namespace

anim::Result<Backdrop> Backdrop::create(render::Assets& assets) {
    Backdrop backdrop;
    render::MeshData plane = render::make_plane({k_half_cells, k_half_cells});
    for (render::Vertex& vertex : plane.vertices) {
        vertex.uv = vertex.uv * k_half_cells; // the texture is two cells wide
    }
    anim::Result<render::MeshId> ground = uploaded(assets.add_mesh(plane), "the ground");
    anim::Result<render::TextureId> checker = add_checker(assets);
    if (!ground || !checker) {
        return std::unexpected{!ground ? std::move(ground).error() : std::move(checker).error()};
    }
    anim::Result<render::MaterialId> material = uploaded(assets.add_material({.base_color = {0.34f, 0.38f, 0.32f},
                                                                              .base_color_texture = *checker,
                                                                              .roughness = 1.0f,
                                                                              .debug_name = "ground"}),
                                                         "the ground's material");
    if (!material) {
        return std::unexpected{std::move(material).error()};
    }
    backdrop.ground_ = *ground;
    backdrop.checker_ = *checker;
    backdrop.ground_material_ = *material;
    return backdrop;
}

void Backdrop::add_to(render::Frame& frame, float cell_size) const {
    frame.background = {0.40f, 0.58f, 0.80f};
    frame.sun = render::Sun{.direction = {-0.4f, -1.0f, -0.3f}, .color = {1.0f, 0.95f, 0.85f}, .intensity = 0.8f};
    frame.add({.mesh = ground_,
               .material = ground_material_,
               .transform = {.scale = math::Vec3{cell_size, 1.0f, cell_size}}});
}

} // namespace bytee::samples
