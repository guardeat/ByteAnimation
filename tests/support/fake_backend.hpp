#pragma once

// A scripted PhysicsBackend without a physics engine: it records every call per ragdoll and returns the state the test
// sets (body transforms, the fastest body's speed, sleep), so PhysicalCharacter's logic is tested exactly and
// deterministically — and a backend that is not Jolt is shown to plug in.

#include <bytee/anim/error.hpp>
#include <bytee/anim/physics_backend.hpp>
#include <bytee/math/transform.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace bytee::tests {

class FakeBackend final : public anim::PhysicsBackend {
public:
    struct Impulse {
        std::size_t body = 0;
        math::Vec3 impulse;
    };

    // Everything about one ragdoll: what it was built from, the calls it got and its scripted state.
    struct Ragdoll {
        std::vector<anim::BodyDesc> bodies; // as built (world transforms at creation)
        anim::RagdollMotors motors;
        std::vector<anim::BodyDrive> drive; // the last drive() (empty before the first)
        int drive_count = 0;
        std::vector<std::vector<math::Transform>> teleports; // every teleport(), in order
        std::vector<Impulse> impulses;                       // every add_impulse(), in order
        int destroy_count = 0;
        // Scripted: what read() returns (the creation transforms until changed; a teleport places them), the fastest
        // body's speed and sleep.
        std::vector<math::Transform> world;
        float max_speed = 0.0f;
        bool asleep = false;
    };

private:
    std::vector<Ragdoll> ragdolls_; // by handle index
    bool full_ = false;             // create_ragdoll() fails with CapacityExceeded

public:
    [[nodiscard]] anim::Result<anim::RagdollHandle> create_ragdoll(const anim::RagdollBuild& build) override {
        if (full_) {
            return anim::make_error(anim::ErrorCode::CapacityExceeded, "fake backend: full");
        }
        Ragdoll& ragdoll = ragdolls_.emplace_back();
        ragdoll.bodies.assign(build.bodies.begin(), build.bodies.end());
        ragdoll.motors = build.motors;
        for (const anim::BodyDesc& body : build.bodies) {
            ragdoll.world.push_back(body.world);
        }
        return anim::RagdollHandle{static_cast<std::uint32_t>(ragdolls_.size() - 1)};
    }
    void destroy_ragdoll(anim::RagdollHandle handle) noexcept override { ++at(handle).destroy_count; }
    void drive(anim::RagdollHandle handle, std::span<const anim::BodyDrive> bodies) noexcept override {
        Ragdoll& ragdoll = at(handle);
        ragdoll.drive.assign(bodies.begin(), bodies.end());
        ++ragdoll.drive_count;
    }
    void read(anim::RagdollHandle handle, std::span<math::Transform> bodies) const noexcept override {
        const Ragdoll& ragdoll = ragdolls_[handle.index()];
        std::ranges::copy(ragdoll.world, bodies.begin());
    }
    void teleport(anim::RagdollHandle handle, std::span<const math::Transform> bodies) noexcept override {
        Ragdoll& ragdoll = at(handle);
        ragdoll.teleports.emplace_back(bodies.begin(), bodies.end());
        ragdoll.world.assign(bodies.begin(), bodies.end());
    }
    void add_impulse(anim::RagdollHandle handle, std::size_t body, math::Vec3 impulse) noexcept override {
        at(handle).impulses.push_back({.body = body, .impulse = impulse});
    }
    [[nodiscard]] float max_speed(anim::RagdollHandle handle) const noexcept override {
        return ragdolls_[handle.index()].max_speed;
    }
    [[nodiscard]] bool is_asleep(anim::RagdollHandle handle) const noexcept override {
        return ragdolls_[handle.index()].asleep;
    }

    // Script: whether the world is full (create_ragdoll() fails with CapacityExceeded).
    void set_full(bool full) noexcept { full_ = full; }

    // Ragdolls by creation order (destroyed ones stay, with their destroy count).
    [[nodiscard]] std::size_t ragdoll_count() const noexcept { return ragdolls_.size(); }
    [[nodiscard]] Ragdoll& ragdoll(std::size_t index = 0) {
        REQUIRE(index < ragdolls_.size());
        return ragdolls_[index];
    }

    // Script: every body where the last drive pulls it — the root at its target, every other body at its target
    // rotation relative to its parent, keeping its offset from the parent as built (bones are rigid).
    void follow_drive(std::size_t index = 0) {
        Ragdoll& ragdoll = this->ragdoll(index);
        REQUIRE(ragdoll.drive.size() == ragdoll.bodies.size());
        for (std::size_t i = 0; i < ragdoll.bodies.size(); ++i) {
            const anim::BodyDesc& body = ragdoll.bodies[i];
            if (!body.parent) {
                ragdoll.world[i] = ragdoll.drive[i].target;
                continue;
            }
            const math::Vec3 offset = (math::inverse(ragdoll.bodies[*body.parent].world) * body.world).translation;
            const math::Transform local{.translation = offset, .rotation = ragdoll.drive[i].target.rotation};
            ragdoll.world[i] = ragdoll.world[*body.parent] * local;
        }
    }
    // Script: the whole body as built, moved rigidly by `motion` (world space).
    void move_rigidly(const math::Transform& motion, std::size_t index = 0) {
        Ragdoll& ragdoll = this->ragdoll(index);
        for (std::size_t i = 0; i < ragdoll.bodies.size(); ++i) {
            ragdoll.world[i] = motion * ragdoll.bodies[i].world;
        }
    }

private:
    [[nodiscard]] Ragdoll& at(anim::RagdollHandle handle) noexcept { return ragdolls_[handle.index()]; }
};

} // namespace bytee::tests
