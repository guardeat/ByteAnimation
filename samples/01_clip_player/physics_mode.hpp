#pragma once

// The clip player's physics mode: the character becomes a powered ragdoll that reacts (hits, falls, gets up) in its
// own small physics world with the ground at y = 0. Its motors are as strong as the animation's stiffness.

#include <bytee/anim/physical_character.hpp>
#include <bytee/anim/pose.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/mat.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/physics/fixed_stepper.hpp>
#include <bytee/physics/world.hpp>

#include <memory>
#include <optional>

namespace bytee::samples {

struct PhysicsModeDesc {
    float size = 1.0f;            // the model's height, in model units
    float meters_per_unit = 1.0f; // of the model
    math::Vec3 facing{0.0f, 0.0f, 1.0f};
};

class PhysicsMode {
private:
    // Declared first: the character's body lives in it. Held by pointer: the character refers to the world object.
    std::unique_ptr<physics::World> world_;
    physics::FixedStepper stepper_; // 60 Hz steps, whatever the frame rate
    anim::PhysicalCharacter character_;
    float meters_per_unit_;
    math::Vec3 facing_;

public:
    // Starts from `pose`. Nothing for a model that cannot react physically (no pelvis).
    [[nodiscard]] static std::optional<PhysicsMode> start(const anim::Skeleton& skeleton, const anim::Pose& pose,
                                                          const PhysicsModeDesc& desc);

    PhysicsMode(std::unique_ptr<physics::World> world, anim::PhysicalCharacter character,
                const PhysicsModeDesc& desc) noexcept;
    PhysicsMode(PhysicsMode&&) noexcept = default;
    // Assigning would replace the world before the character whose body lives in it: reset, then start again.
    PhysicsMode& operator=(PhysicsMode&&) = delete;

    [[nodiscard]] const anim::PhysicalCharacter& character() const noexcept { return character_; }

    // Changes the body's velocity by about `speed` (m/s) at `joint`, from the character's side: a stagger, or a
    // knock-down.
    void hit(anim::JointIndex joint, float speed);
    void get_up() noexcept { character_.get_up(); }

    // Drives the ragdoll toward `pose`, steps the world and replaces `pose` with the reacting one. Returns where the
    // reactions put the character: model space -> the scene (in model units).
    [[nodiscard]] math::Mat4 update(anim::Pose& pose, float seconds);
};

} // namespace bytee::samples
