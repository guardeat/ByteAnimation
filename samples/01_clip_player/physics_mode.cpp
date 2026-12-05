#include "physics_mode.hpp"

#include <bytee/math/transform.hpp>
#include <bytee/samples/ground.hpp>

#include <cmath>
#include <utility>

namespace bytee::samples {

std::optional<PhysicsMode> PhysicsMode::start(const anim::Skeleton& skeleton, const anim::Pose& pose,
                                              const PhysicsModeDesc& desc) {
    // A human (1.75 m) weighs about 70 kg; smaller and larger characters by volume.
    const float height = desc.size * desc.meters_per_unit;
    const float mass = 70.0f * std::pow(height / 1.75f, 3.0f);
    auto world = std::make_unique<physics::World>(*physics::World::create());
    if (!add_ground(*world)) {
        return std::nullopt;
    }
    anim::Result<anim::PhysicalCharacter> character = anim::PhysicalCharacter::create(
        *world, skeleton, pose, {},
        {.body = {.meters_per_unit = desc.meters_per_unit, .total_mass = mass, .forward = desc.facing}});
    if (!character) {
        return std::nullopt;
    }
    return std::optional<PhysicsMode>{std::in_place, std::move(world), *std::move(character), desc};
}

PhysicsMode::PhysicsMode(std::unique_ptr<physics::World> world, anim::PhysicalCharacter character,
                         const PhysicsModeDesc& desc) noexcept
    : world_(std::move(world))
    , character_(std::move(character))
    , meters_per_unit_(desc.meters_per_unit)
    , facing_(desc.facing) {}

void PhysicsMode::hit(anim::JointIndex joint, float speed) {
    const math::Vec3 side = character_.placement().rotation * math::cross(math::axis::y, facing_);
    character_.hit(joint, side * (speed * character_.mass()));
}

math::Mat4 PhysicsMode::update(anim::Pose& pose, float seconds) {
    character_.update(pose, seconds);
    stepper_.advance(*world_, seconds);
    character_.read_pose(pose);
    const math::Transform& placement = character_.placement();
    return math::to_mat4(
        {.translation = placement.translation * (1.0f / meters_per_unit_), .rotation = placement.rotation});
}

} // namespace bytee::samples
