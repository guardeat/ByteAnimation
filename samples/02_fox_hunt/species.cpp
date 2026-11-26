#include "species.hpp"

#include <bytee/anim/pose.hpp>
#include <bytee/samples/model_info.hpp>

#include <cmath>
#include <utility>
#include <vector>

namespace bytee::samples {

const anim::Clip& Species::clip(std::string_view name) const noexcept {
    for (const anim::Clip& clip : model.asset.clips) {
        if (clip.name() == name) {
            return clip;
        }
    }
    return model.asset.clips.front();
}

math::Transform Species::placement(math::Vec3 position, float heading) const noexcept {
    // Turn the model's forward onto +Z first, then by the heading.
    const float model_heading = std::atan2(facing.x, facing.z);
    return {.translation = position,
            .rotation = math::from_axis_angle(math::axis::y, heading - model_heading),
            .scale = math::Vec3{scale, scale, scale}};
}

anim::Result<Species> load_species(const std::filesystem::path& path, ScenePass& scene, const SpeciesOptions& options) {
    anim::Result<CharacterModel> model = load_character_model(path);
    if (!model) {
        return std::unexpected{std::move(model).error()};
    }
    if (model->asset.clips.empty()) {
        return anim::make_error(anim::ErrorCode::InvalidData, "'{}' has no clips", path.string());
    }
    core::Result<MeshId> mesh = scene.add_mesh(model->vertices, model->indices);
    if (!mesh) {
        return anim::make_error(anim::ErrorCode::InvalidData, "cannot upload '{}': {}", path.string(),
                                mesh.error().message());
    }

    Species species{.model = *std::move(model), .mesh = *mesh, .albedo = options.albedo};
    const anim::Skeleton& skeleton = species.skeleton();
    std::vector<math::Transform> rest(skeleton.joint_count());
    anim::to_model(skeleton, anim::Pose{skeleton}, rest);
    math::Vec3 low{1e30f, 1e30f, 1e30f};
    math::Vec3 high = -low;
    for (const math::Transform& joint : rest) {
        low = math::min(low, joint.translation);
        high = math::max(high, joint.translation);
    }
    const float size = math::length(high - low);
    species.scale = options.height / std::max(high.y - low.y, 1e-3f);
    std::optional<anim::JointIndex> head = joint_containing(skeleton, "head");
    if (!head) {
        head = joint_containing(skeleton, "neck");
    }
    species.facing = estimate_facing(skeleton, rest, head, size);
    if (options.ragdoll) {
        anim::Result<anim::RagdollDesc> desc = anim::make_ragdoll_desc(
            skeleton, {.meters_per_unit = species.scale, .total_mass = options.mass, .forward = species.facing});
        if (!desc) {
            return std::unexpected{std::move(desc).error()};
        }
        species.ragdoll = *std::move(desc);
    }
    return species;
}

} // namespace bytee::samples
