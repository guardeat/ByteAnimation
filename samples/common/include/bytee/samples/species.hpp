#pragma once

// A species: one character model loaded once and shared by every instance of it (the hunter, every fox), with what
// the game derives from it: its scale to meters, its forward, its ragdoll and its clips by name.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/ragdoll.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/samples/character_model.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <filesystem>
#include <optional>
#include <string_view>

namespace bytee::samples {

struct SpeciesOptions {
    float height = 1.0f;                       // meters: the rest pose's joints span this much vertically
    float mass = 70.0f;                        // kg, for the ragdoll
    bool ragdoll = false;                      // build a ragdoll description
    math::Vec4 albedo{0.8f, 0.6f, 0.5f, 1.0f}; // linear
};

struct Species {
    CharacterModel model;
    MeshId mesh;
    math::Vec4 albedo;
    float scale = 1.0f;                  // model units -> meters
    math::Vec3 facing{0.0f, 0.0f, 1.0f}; // forward in model space (estimated)
    std::optional<anim::RagdollDesc> ragdoll;

    [[nodiscard]] const anim::Skeleton& skeleton() const noexcept { return model.asset.skeleton; }
    // The clip named `name`, or the first clip.
    [[nodiscard]] const anim::Clip& clip(std::string_view name) const noexcept;
    // The placement of an instance at `position` (meters, on the ground) facing `heading` (radians about +Y, 0: +Z),
    // with the species' scale: model space -> world.
    [[nodiscard]] math::Transform placement(math::Vec3 position, float heading) const noexcept;
};

// Loads `path` (it needs at least one clip) and uploads its mesh to `scene`.
[[nodiscard]] anim::Result<Species> load_species(const std::filesystem::path& path, ScenePass& scene,
                                                 const SpeciesOptions& options);

} // namespace bytee::samples
