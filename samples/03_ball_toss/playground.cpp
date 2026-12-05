#include "playground.hpp"

#include <bytee/math/transform.hpp>
#include <bytee/physics/fixed_stepper.hpp>
#include <bytee/samples/ground.hpp>

#include <algorithm>
#include <array>
#include <deque>
#include <optional>

namespace bytee::samples {

namespace {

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

struct LiveBall {
    physics::BodyId body;
    BallKind kind;
    float thrown_at; // the playground's clock
};

// The game's collision layers: everything collides (static scenery never with scenery, which BytePhysics knows).
struct Layers {
    physics::CollisionMatrix matrix;
    physics::Layer scenery = *matrix.add("scenery");
    physics::Layer balls = *matrix.add("balls");
    physics::Layer characters = *matrix.add("characters");
};

} // namespace

struct Playground::Impl {
    Layers layers;
    physics::World world =
        *physics::World::create({.layers = layers.matrix, .capacity = {.bodies = 2048, .contact_events = 4096}});
    physics::FixedStepper stepper; // 60 Hz steps, whatever the frame rate
    std::deque<LiveBall> balls;    // oldest first
    std::vector<BallImpact> impacts;
    float clock = 0.0f;

    Impl() {
        static_cast<void>(add_ground(world));
        for (const Block& block : k_blocks) {
            static_cast<void>(world.create_body({.shape = physics::Box{.half_extents = block.half_extents},
                                                 .transform = {.translation = block.center},
                                                 .motion = physics::MotionType::Static,
                                                 .layer = layers.scenery}));
        }
    }

    [[nodiscard]] const LiveBall* find(physics::BodyId body) const {
        const auto live = std::ranges::find(balls, body, &LiveBall::body);
        return live == balls.end() ? nullptr : &*live;
    }

    // The last step's contacts of a ball with a part of a character's body: impacts when it closed in fast enough.
    void collect_impacts() {
        for (const physics::ContactEvent& contact : world.contacts()) {
            const LiveBall* ball = find(contact.a);
            const bool first_is_ball = ball != nullptr;
            if (ball == nullptr) {
                ball = find(contact.b);
            }
            // Contact events name the articulation part a body is: the part of a character's body the ball struck.
            const std::optional<physics::PartRef> part = first_is_ball ? contact.part_b : contact.part_a;
            if (ball == nullptr || !part || contact.closing_speed < k_min_closing_speed) {
                continue;
            }
            // The normal points from a into b: from the ball into the part when the ball is a.
            const math::Vec3 into_part = first_is_ball ? contact.normal : -contact.normal;
            impacts.push_back({.part = *part,
                               .point = contact.point,
                               .impulse = into_part * (world.mass(ball->body) * contact.closing_speed),
                               .ball_age = clock - ball->thrown_at});
        }
    }
};

Playground::Playground()
    : impl_(std::make_unique<Impl>()) {}

Playground::~Playground() = default;

physics::World& Playground::world() noexcept {
    return impl_->world;
}

physics::Layer Playground::character_layer() const noexcept {
    return impl_->layers.characters;
}

void Playground::throw_ball(BallKind kind, math::Vec3 position, math::Vec3 velocity) {
    if (impl_->balls.size() >= k_max_balls) {
        impl_->world.destroy_body(impl_->balls.front().body);
        impl_->balls.pop_front();
    }
    const bool heavy = kind == BallKind::Heavy;
    const physics::Result<physics::BodyId> body = impl_->world.create_body({
        .shape = physics::Sphere{.radius = heavy ? k_heavy_radius : k_light_radius},
        .transform = {.translation = position},
        .layer = impl_->layers.balls,
        .mass = heavy ? k_heavy_mass : k_light_mass,
        .material = {.friction = 0.6f, .restitution = heavy ? 0.2f : 0.6f},
        .linear_damping = 0.3f, // balls roll to a stop on the field instead of forever
        .angular_damping = 0.6f,
        .linear_velocity = velocity,
        .continuous = true, // fast balls never pass through a thin leg
    });
    if (body) {
        impl_->balls.push_back({.body = *body, .kind = kind, .thrown_at = impl_->clock});
    }
}

void Playground::step(float seconds) {
    impl_->impacts.clear();
    impl_->stepper.advance(seconds, [this](float step) {
        impl_->clock += step;
        impl_->world.step(step);
        impl_->collect_impacts();
    });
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
    for (const LiveBall& ball : impl_->balls) {
        out.push_back({.transform = math::to_mat4(impl_->world.transform(ball.body)), .kind = ball.kind});
    }
}

std::size_t Playground::ball_count() const noexcept {
    return impl_->balls.size();
}

} // namespace bytee::samples
