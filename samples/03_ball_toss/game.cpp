#include "game.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>
#include <bytee/render/mesh.hpp>
#include <bytee/samples/upload.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace bytee::samples {

namespace {

constexpr int k_fox_count = 8;
constexpr float k_fox_mass = 6.0f;     // kg
constexpr float k_own_ball_age = 0.3f; // seconds a fresh ball cannot hit its thrower (it leaves from his chest)
constexpr math::Vec3 k_thrower_color{0.35f, 0.45f, 0.30f};
constexpr math::Vec3 k_fox_color{0.85f, 0.42f, 0.12f};
constexpr math::Vec3 k_light_ball_color{0.9f, 0.15f, 0.1f};
constexpr math::Vec3 k_heavy_ball_color{0.25f, 0.2f, 0.35f};
constexpr math::Vec3 k_block_color{0.55f, 0.4f, 0.25f};
constexpr math::Vec4 k_arc_color{1.0f, 0.9f, 0.3f, 0.8f};

// The level never moves: one static group.
anim::Result<render::StaticGroupId> add_blocks(render::Assets& assets, std::span<const Block> blocks) {
    anim::Result<render::MeshId> cube = uploaded(assets.add_mesh(render::make_box({1.0f, 1.0f, 1.0f})), "a block");
    anim::Result<render::MaterialId> wood =
        uploaded(assets.add_material({.base_color = k_block_color}), "the blocks' material");
    if (!cube || !wood) {
        return std::unexpected{!cube ? std::move(cube).error() : std::move(wood).error()};
    }
    std::vector<render::Object> objects;
    for (const Block& block : blocks) {
        objects.push_back(
            {.mesh = *cube,
             .material = *wood,
             .transform = {.translation = block.center, .rotation = block.rotation, .scale = block.half_extents}});
    }
    return uploaded(assets.add_static_group(objects), "the blocks");
}

} // namespace

anim::Result<std::unique_ptr<Game>> Game::create(const std::filesystem::path& assets, render::Assets& render_assets) {
    anim::Result<Species> thrower = load_species(assets / "CesiumMan.glb", render_assets,
                                                 {.height = 1.75f, .ragdoll = true, .color = k_thrower_color});
    anim::Result<Species> fox = load_species(
        assets / "Fox.glb", render_assets, {.height = 0.6f, .mass = k_fox_mass, .ragdoll = true, .color = k_fox_color});
    if (!thrower || !fox) {
        return std::unexpected{!thrower ? std::move(thrower).error() : std::move(fox).error()};
    }
    auto playground = std::make_unique<Playground>();
    anim::Result<Props> props = create_props(render_assets, playground->blocks());
    if (!props) {
        return std::unexpected{std::move(props).error()};
    }
    auto game = std::make_unique<Game>(std::move(playground), *std::move(thrower), *std::move(fox), *props);
    game->thrower_ = Thrower::create(game->thrower_species_, *game->playground_, {});
    for (int i = 0; i < k_fox_count && game->thrower_; ++i) {
        const float slot = static_cast<float>(i);
        const float angle = 2.0f * std::numbers::pi_v<float> * slot / static_cast<float>(k_fox_count);
        const math::Vec3 position = math::Vec3{std::sin(angle), 0.0f, std::cos(angle)} * (4.0f + 0.6f * slot);
        std::unique_ptr<Fox> fox_instance = Fox::create(game->fox_species_, *game->playground_, position, angle);
        if (!fox_instance) {
            return anim::make_error(anim::ErrorCode::InvalidData, "cannot build a fox's body");
        }
        game->foxes_.push_back(std::move(fox_instance));
    }
    if (!game->thrower_) {
        return anim::make_error(anim::ErrorCode::InvalidData, "cannot build the thrower's body");
    }
    game->camera_.update({}, game->thrower_->position());
    return game;
}

anim::Result<Game::Props> Game::create_props(render::Assets& assets, std::span<const Block> blocks) {
    anim::Result<Backdrop> backdrop = Backdrop::create(assets);
    if (!backdrop) {
        return std::unexpected{std::move(backdrop).error()};
    }
    const auto add_ball_material = [&](math::Vec3 color) {
        return uploaded(assets.add_material({.base_color = color, .base_color_texture = backdrop->checker()}),
                        "a ball's material");
    };
    anim::Result<render::MeshId> ball = uploaded(assets.add_mesh(render::make_sphere(1.0f)), "a ball");
    anim::Result<render::MaterialId> light = add_ball_material(k_light_ball_color);
    anim::Result<render::MaterialId> heavy = add_ball_material(k_heavy_ball_color);
    anim::Result<render::StaticGroupId> level = add_blocks(assets, blocks);
    if (!ball) {
        return std::unexpected{std::move(ball).error()};
    }
    if (!light || !heavy) {
        return std::unexpected{!light ? std::move(light).error() : std::move(heavy).error()};
    }
    if (!level) {
        return std::unexpected{std::move(level).error()};
    }
    return Props{.backdrop = *backdrop, .ball = *ball, .light_ball = *light, .heavy_ball = *heavy, .blocks = *level};
}

Game::Game(std::unique_ptr<Playground> playground, Species thrower, Species fox, const Props& props)
    : playground_(std::move(playground))
    , thrower_species_(std::move(thrower))
    , fox_species_(std::move(fox))
    , props_(props) {}

Game::~Game() = default;

void Game::update(const GameInput& input, float seconds) {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point start = Clock::now();
    camera_.update(input.turn, thrower_->position());
    if (const std::optional<BallThrow> thrown =
            thrower_->update(seconds, input.thrower, camera_.yaw, camera_.direction, options_)) {
        playground_->throw_ball(thrown->kind, thrown->position, thrown->velocity);
        ++stats_.throws;
    }
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        fox->update(seconds, *playground_, random_);
    }
    const Clock::time_point stepping = Clock::now();
    playground_->step(seconds);
    const Clock::time_point stepped = Clock::now();
    thrower_->finish();
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        fox->finish();
    }
    react_to_impacts();

    const Clock::time_point end = Clock::now();
    stats_.physics_ms = std::chrono::duration<double, std::milli>(stepped - stepping).count();
    stats_.update_ms = std::chrono::duration<double, std::milli>(end - start).count();
    stats_.worst_ms = std::max(stats_.worst_ms, stats_.update_ms);
    stats_.balls = playground_->ball_count();
}

// Each ball impact hits the joint of the body part it struck (contact events name the part). The physics has already
// pushed that part; hit() adds the reaction on top: the stiffness dip that makes a stagger, or the knock-down when the
// impulse is large for the body's mass (it pushes the part once more, which reads well on screen).
void Game::react_to_impacts() {
    for (const BallImpact& impact : playground_->impacts()) {
        if (impact.part.articulation == thrower_->body().articulation()) {
            if (impact.ball_age > k_own_ball_age) {
                thrower_->body().hit(thrower_->body().part_joint(impact.part.part), impact.impulse);
                ++stats_.thrower_hits;
            }
            continue;
        }
        const auto struck = std::ranges::find_if(foxes_, [&](const std::unique_ptr<Fox>& fox) {
            return fox->body().articulation() == impact.part.articulation;
        });
        if (struck == foxes_.end()) {
            continue;
        }
        Fox& fox = **struck;
        const bool was_up = fox.body().is_up();
        fox.hit(fox.body().part_joint(impact.part.part), impact.impulse);
        ++stats_.hits;
        if (was_up && !fox.body().is_up()) {
            ++stats_.knock_downs;
        }
    }
}

render::Camera Game::show(render::Frame& frame) {
    props_.backdrop.add_to(frame);
    frame.add(props_.blocks);
    frame.add({.mesh = thrower_species_.mesh, .material = thrower_species_.material}, thrower_->body().skin());
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        frame.add({.mesh = fox_species_.mesh, .material = fox_species_.material}, fox->body().skin());
    }
    playground_->balls(balls_);
    for (const BallView& ball : balls_) {
        const bool heavy = ball.kind == BallKind::Heavy;
        const float radius = heavy ? Playground::k_heavy_radius : Playground::k_light_radius;
        math::Transform transform = ball.transform;
        transform.scale = {radius, radius, radius};
        frame.add(
            {.mesh = props_.ball, .material = heavy ? props_.heavy_ball : props_.light_ball, .transform = transform});
    }
    if (thrower_->charge() > 0.0f) {
        add_throw_arc(frame);
    }
    return camera_.camera();
}

// Where a ball thrown now would fly (no air drag, like the simulation), until it reaches the ground.
void Game::add_throw_arc(render::Frame& frame) const {
    constexpr float k_step = 0.04f; // seconds
    constexpr math::Vec3 k_gravity{0.0f, -9.81f, 0.0f};
    const BallThrow aimed = thrower_->aimed_throw(BallKind::Light);
    math::Vec3 position = aimed.position;
    math::Vec3 velocity = aimed.velocity;
    for (int i = 0; i < 60 && position.y > 0.0f; ++i) {
        const math::Vec3 next = position + velocity * k_step;
        velocity += k_gravity * k_step;
        frame.add_line(position, next, k_arc_color);
        position = next;
    }
}

GameInput Game::autopilot(float seconds) {
    autopilot_time_ += seconds;
    GameInput input{.thrower = {.move = {0.4f, 0.6f}}};
    const Fox* target = nullptr;
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        if (fox->body().is_up() &&
            (target == nullptr || math::distance(fox->body().position(), thrower_->position()) <
                                      math::distance(target->body().position(), thrower_->position()))) {
            target = fox.get();
        }
    }
    if (target != nullptr) {
        const math::Vec3 to = target->body().position() - thrower_->position();
        const float wanted = std::atan2(to.x, to.z);
        input.turn.x = -math::wrap_angle(wanted - camera_.yaw); // FollowCamera turns by -x
        const float below = std::atan2(1.4f, math::length(to)); // look down from eye height to the fox
        input.turn.y = below - camera_.pitch;
    }
    const float cycle = std::fmod(autopilot_time_, 1.4f);
    input.thrower.charge = cycle < 0.8f; // wind up 0.8 s, then release
    input.thrower.heavy = std::fmod(autopilot_time_, 5.0f) < seconds;
    return input;
}

} // namespace bytee::samples
