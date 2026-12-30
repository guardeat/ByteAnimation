#pragma once

// Where every sample plays: a checkered ground in the sun, under a blue sky.

#include <bytee/anim/error.hpp>
#include <bytee/render/assets.hpp>
#include <bytee/render/frame.hpp>

namespace bytee::samples {

class Backdrop {
private:
    render::MeshId ground_;
    render::MaterialId ground_material_;
    render::TextureId checker_;

public:
    [[nodiscard]] static anim::Result<Backdrop> create(render::Assets& assets);

    // `cell_size`: of the ground's checkers, in world units.
    void add_to(render::Frame& frame, float cell_size = 1.0f) const;

    // Two by two fields, light and dark: also makes the spin of a ball visible.
    [[nodiscard]] render::TextureId checker() const noexcept { return checker_; }
};

} // namespace bytee::samples
