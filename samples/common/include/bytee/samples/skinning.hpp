#pragma once

// Skin matrices for GPU skinning: a skin joint's model-space matrix times its inverse bind matrix, placed in the scene.

#include <bytee/anim/gltf.hpp>
#include <bytee/math/mat.hpp>

#include <cstddef>
#include <span>

namespace bytee::samples {

// out[j] = placement * model[skin.joints[j]] * skin.inverse_bind_matrices[j]; `model` per skeleton joint, `out` per
// skin joint.
inline void skin_matrices(const anim::GltfSkin& skin, std::span<const math::Mat4> model, const math::Mat4& placement,
                          std::span<math::Mat4> out) noexcept {
    for (std::size_t j = 0; j < skin.joints.size() && j < out.size(); ++j) {
        out[j] = placement * model[skin.joints[j]] * skin.inverse_bind_matrices[j];
    }
}

} // namespace bytee::samples
