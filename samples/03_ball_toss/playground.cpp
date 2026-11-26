#include "playground.hpp"

#include <bytee/anim/jolt_backend.hpp>

// Jolt.h must come before every other Jolt header.
// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
// clang-format on
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <optional>

namespace bytee::samples {

namespace {

// The game's object layers, and its two broad-phase layers (scenery; everything that moves).
namespace layers {
constexpr JPH::ObjectLayer k_scenery = 0;
constexpr JPH::ObjectLayer k_balls = 1;
constexpr JPH::ObjectLayer k_characters = 2;
} // namespace layers

constexpr std::size_t k_max_balls = 40;
constexpr float k_light_mass = 0.45f;       // kg: a football
constexpr float k_heavy_mass = 5.0f;        // kg: a medicine ball
constexpr float k_min_closing_speed = 0.8f; // m/s: slower touches (a ball resting against a leg) are no impact

// The level: a walled pen around the field, walls inside it (one with an opening, a corridor), a pillar, a stack of
// crates and a low bench.
constexpr float k_wall_height = 0.6f; // half heights below
constexpr std::array k_blocks{
    Block{.center = {0.0f, k_wall_height, 13.0f}, .half_extents = {13.25f, k_wall_height, 0.25f}},
    Block{.center = {0.0f, k_wall_height, -13.0f}, .half_extents = {13.25f, k_wall_height, 0.25f}},
    Block{.center = {13.0f, k_wall_height, 0.0f}, .half_extents = {0.25f, k_wall_height, 13.25f}},
    Block{.center = {-13.0f, k_wall_height, 0.0f}, .half_extents = {0.25f, k_wall_height, 13.25f}},
    Block{.center = {-7.5f, k_wall_height, -4.0f}, .half_extents = {3.5f, k_wall_height, 0.2f}}, // an opening between
    Block{.center = {-0.5f, k_wall_height, -4.0f}, .half_extents = {2.0f, k_wall_height, 0.2f}}, // these two
    Block{.center = {6.0f, k_wall_height, -6.5f}, .half_extents = {0.2f, k_wall_height, 3.0f}},  // a corridor
    Block{.center = {8.0f, k_wall_height, -6.5f}, .half_extents = {0.2f, k_wall_height, 3.0f}},
    Block{.center = {-6.0f, 1.2f, 7.0f}, .half_extents = {0.4f, 1.2f, 0.4f}}, // a pillar
    Block{.center = {3.0f, 0.4f, 6.0f}, .half_extents = {0.4f, 0.4f, 0.4f}},  // crates
    Block{.center = {3.9f, 0.4f, 6.2f}, .half_extents = {0.4f, 0.4f, 0.4f}},
    Block{.center = {3.4f, 1.2f, 6.1f}, .half_extents = {0.4f, 0.4f, 0.4f}},
    Block{.center = {-4.0f, 0.25f, 3.0f}, .half_extents = {2.0f, 0.25f, 0.5f}}, // a low bench
};

JPH::Vec3 to_jolt(math::Vec3 v) {
    return {v.x, v.y, v.z};
}
math::Vec3 from_jolt(JPH::Vec3 v) {
    return {v.GetX(), v.GetY(), v.GetZ()};
}

math::Mat4 from_jolt(const JPH::RMat44& m) {
    math::Mat4 out;
    for (JPH::uint column = 0; column < 4; ++column) {
        const JPH::Vec4 c = m.GetColumn4(column);
        out.columns[column] = {c.GetX(), c.GetY(), c.GetZ(), c.GetW()};
    }
    return out;
}

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return JPH::BroadPhaseLayer{layer == layers::k_scenery ? JPH::uint8{0} : JPH::uint8{1}};
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
        return layer == JPH::BroadPhaseLayer{0} ? "scenery" : "moving";
    }
#endif
};

// Everything collides, except scenery with scenery.
class ObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad_phase) const override {
        return layer != layers::k_scenery || broad_phase != JPH::BroadPhaseLayer{0};
    }
};

class ObjectPairs final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return a != layers::k_scenery || b != layers::k_scenery;
    }
};

// The game initializes Jolt itself (the backend never does): allocator, factory, types.
struct JoltRegistry {
    JoltRegistry() {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }
    ~JoltRegistry() {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
    JoltRegistry(const JoltRegistry&) = delete;
    JoltRegistry& operator=(const JoltRegistry&) = delete;
};

struct LiveBall {
    JPH::BodyID body;
    BallKind kind;
    float thrown_at; // the playground's clock
};

} // namespace

struct Playground::Impl final : JPH::ContactListener {
    JoltRegistry registry; // first: Jolt stays initialized until everything below is gone
    BroadPhaseLayers broad_phase_layers;
    ObjectVsBroadPhase object_vs_broad_phase;
    ObjectPairs object_pairs;
    JPH::TempAllocatorImpl temp_allocator{8 * 1024 * 1024};
    // One thread: the contact listener below runs on the game's thread, so it needs no lock.
    JPH::JobSystemSingleThreaded job_system{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    std::optional<anim::JoltBackend> backend; // after the system it refers to
    std::deque<LiveBall> balls;               // oldest first
    std::vector<BallImpact> impacts;
    float clock = 0.0f;

    Impl() {
        system.Init(2048, 0, 8192, 8192, broad_phase_layers, object_vs_broad_phase, object_pairs);
        system.SetContactListener(this);
        add_scenery({0.0f, -1.0f, 0.0f}, {60.0f, 1.0f, 60.0f});
        for (const Block& block : k_blocks) {
            add_scenery(block.center, block.half_extents);
        }
        backend.emplace(system, anim::JoltBackendDesc{.object_layer = layers::k_characters});
    }

    ~Impl() override {
        backend.reset(); // characters are gone already; their bodies leave before the system
        for (const LiveBall& ball : balls) {
            remove(ball.body);
        }
    }

    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    void add_scenery(math::Vec3 center, math::Vec3 half_extents) {
        const JPH::BodyCreationSettings settings{new JPH::BoxShape(to_jolt(half_extents)), to_jolt(center),
                                                 JPH::Quat::sIdentity(), JPH::EMotionType::Static, layers::k_scenery};
        static_cast<void>(system.GetBodyInterface().CreateAndAddBody(settings, JPH::EActivation::DontActivate));
    }

    void remove(JPH::BodyID body) {
        JPH::BodyInterface& bodies = system.GetBodyInterface();
        bodies.RemoveBody(body);
        bodies.DestroyBody(body);
    }

    [[nodiscard]] float age_of(const JPH::Body& ball) const {
        for (const LiveBall& live : balls) {
            if (live.body == ball.GetID()) {
                return clock - live.thrown_at;
            }
        }
        return 0.0f;
    }

    // A ball touching a character's body: an impact when it closes in fast enough.
    void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                        JPH::ContactSettings&) override {
        const bool first_is_ball = body1.GetObjectLayer() == layers::k_balls;
        const JPH::Body& ball = first_is_ball ? body1 : body2;
        const JPH::Body& part = first_is_ball ? body2 : body1;
        if (ball.GetObjectLayer() != layers::k_balls || part.GetObjectLayer() != layers::k_characters) {
            return;
        }
        // The manifold's normal points from body 1 to body 2: flip it to point from the ball into the part.
        const math::Vec3 into_part =
            from_jolt(first_is_ball ? manifold.mWorldSpaceNormal : -manifold.mWorldSpaceNormal);
        const float closing = math::dot(from_jolt(ball.GetLinearVelocity() - part.GetLinearVelocity()), into_part);
        if (closing < k_min_closing_speed) {
            return;
        }
        const float mass = 1.0f / ball.GetMotionProperties()->GetInverseMass();
        impacts.push_back({.point = from_jolt(JPH::Vec3(manifold.GetWorldSpaceContactPointOn1(0))),
                           .impulse = into_part * (mass * closing),
                           .ball_age = age_of(ball)});
    }
};

Playground::Playground()
    : impl_(std::make_unique<Impl>()) {}

Playground::~Playground() = default;

anim::PhysicsBackend& Playground::backend() noexcept {
    return *impl_->backend;
}

void Playground::throw_ball(BallKind kind, math::Vec3 position, math::Vec3 velocity) {
    if (impl_->balls.size() >= k_max_balls) {
        impl_->remove(impl_->balls.front().body);
        impl_->balls.pop_front();
    }
    const bool heavy = kind == BallKind::Heavy;
    JPH::BodyCreationSettings settings{new JPH::SphereShape(heavy ? k_heavy_radius : k_light_radius), to_jolt(position),
                                       JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, layers::k_balls};
    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = heavy ? k_heavy_mass : k_light_mass;
    settings.mRestitution = heavy ? 0.2f : 0.6f;
    settings.mFriction = 0.6f;
    settings.mLinearDamping = 0.3f; // balls roll to a stop on the field instead of forever
    settings.mAngularDamping = 0.6f;
    settings.mLinearVelocity = to_jolt(velocity);
    const JPH::BodyID body = impl_->system.GetBodyInterface().CreateAndAddBody(settings, JPH::EActivation::Activate);
    if (!body.IsInvalid()) {
        impl_->balls.push_back({.body = body, .kind = kind, .thrown_at = impl_->clock});
    }
}

void Playground::step(float seconds) {
    impl_->impacts.clear();
    impl_->clock += seconds;
    impl_->system.Update(seconds, 1, &impl_->temp_allocator, &impl_->job_system);
}

std::span<const BallImpact> Playground::impacts() const noexcept {
    return impl_->impacts;
}

std::span<const Block> Playground::blocks() const noexcept {
    return k_blocks;
}

// Pushes the circle out of every block it overlaps (seen from above), which removes only the part of the move that
// went into the block: the rest slides along its side. Two passes settle corners where blocks meet.
math::Vec3 Playground::keep_clear(math::Vec3 position, float radius) const noexcept {
    for (int pass = 0; pass < 2; ++pass) {
        for (const Block& block : k_blocks) {
            const math::Vec2 low{block.center.x - block.half_extents.x, block.center.z - block.half_extents.z};
            const math::Vec2 high{block.center.x + block.half_extents.x, block.center.z + block.half_extents.z};
            const math::Vec2 point{position.x, position.z};
            const math::Vec2 nearest{std::clamp(point.x, low.x, high.x), std::clamp(point.y, low.y, high.y)};
            const math::Vec2 away = point - nearest;
            const float distance = math::length(away);
            if (distance >= radius) {
                continue;
            }
            math::Vec2 push;
            if (distance > 1e-5f) {
                push = away * ((radius - distance) / distance);
            } else { // the center is inside: leave through the nearest side
                const float left = point.x - low.x + radius;
                const float right = high.x - point.x + radius;
                const float back = point.y - low.y + radius;
                const float front = high.y - point.y + radius;
                const float least = std::min({left, right, back, front});
                push = least == left    ? math::Vec2{-left, 0.0f}
                       : least == right ? math::Vec2{right, 0.0f}
                       : least == back  ? math::Vec2{0.0f, -back}
                                        : math::Vec2{0.0f, front};
            }
            position.x += push.x;
            position.z += push.y;
        }
    }
    return position;
}

void Playground::balls(std::vector<BallView>& out) const {
    out.clear();
    const JPH::BodyInterface& bodies = impl_->system.GetBodyInterface();
    for (const LiveBall& ball : impl_->balls) {
        out.push_back({.transform = from_jolt(bodies.GetWorldTransform(ball.body)), .kind = ball.kind});
    }
}

std::size_t Playground::ball_count() const noexcept {
    return impl_->balls.size();
}

} // namespace bytee::samples
