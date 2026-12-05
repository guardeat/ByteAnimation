#include "game.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/math/transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>

namespace bytee::samples {

namespace {

constexpr int k_fox_count = 8;
constexpr float k_fox_mass = 6.0f;     // kg
constexpr float k_reach = 0.45f;       // meters: an impact farther than this from every joint hits no one
constexpr float k_own_ball_age = 0.3f; // seconds a fresh ball cannot hit its thrower (it leaves from his chest)
constexpr math::Vec4 k_thrower_color{0.35f, 0.45f, 0.30f, 1.0f};
constexpr math::Vec4 k_fox_color{0.85f, 0.42f, 0.12f, 1.0f};
constexpr math::Vec4 k_light_ball_color{0.9f, 0.15f, 0.1f, 1.0f};
constexpr math::Vec4 k_heavy_ball_color{0.25f, 0.2f, 0.35f, 1.0f};
constexpr math::Vec4 k_block_color{0.55f, 0.4f, 0.25f, 1.0f};
constexpr math::Vec4 k_arc_color{1.0f, 0.9f, 0.3f, 0.8f};

anim::Result<MeshId> upload(ScenePass& scene, const MeshData& mesh, std::string_view what) {
    core::Result<MeshId> id = scene.add_mesh(mesh);
    if (!id) {
        return anim::make_error(anim::ErrorCode::InvalidData, "cannot upload {}: {}", what, id.error().message());
    }
    return *id;
}

} // namespace

anim::Result<std::unique_ptr<Game>> Game::create(const std::filesystem::path& assets, ScenePass& scene) {
    anim::Result<Species> thrower =
        load_species(assets / "CesiumMan.glb", scene, {.height = 1.75f, .ragdoll = true, .albedo = k_thrower_color});
    anim::Result<Species> fox = load_species(
        assets / "Fox.glb", scene, {.height = 0.6f, .mass = k_fox_mass, .ragdoll = true, .albedo = k_fox_color});
    if (!thrower || !fox) {
        return std::unexpected{!thrower ? std::move(thrower).error() : std::move(fox).error()};
    }
    auto playground = std::make_unique<Playground>();
    anim::Result<MeshId> light_ball = upload(scene, make_sphere(Playground::k_light_radius), "a ball");
    anim::Result<MeshId> heavy_ball = upload(scene, make_sphere(Playground::k_heavy_radius), "a ball");
    if (!light_ball || !heavy_ball) {
        return std::unexpected{!light_ball ? std::move(light_ball).error() : std::move(heavy_ball).error()};
    }
    Meshes meshes{.light_ball = *light_ball, .heavy_ball = *heavy_ball, .blocks = {}};
    for (const Block& block : playground->blocks()) {
        anim::Result<MeshId> mesh = upload(scene, make_box(block.half_extents), "a block");
        if (!mesh) {
            return std::unexpected{std::move(mesh).error()};
        }
        meshes.blocks.push_back(*mesh);
    }
    auto game = std::make_unique<Game>(std::move(playground), *std::move(thrower), *std::move(fox), std::move(meshes));
    Playground& playground_ref = *game->playground_;
    game->thrower_ =
        Thrower::create(game->thrower_species_, playground_ref.world(), playground_ref.character_layer(), {});
    for (int i = 0; i < k_fox_count && game->thrower_; ++i) {
        const float slot = static_cast<float>(i);
        const float angle = 2.0f * std::numbers::pi_v<float> * slot / static_cast<float>(k_fox_count);
        const math::Vec3 position = math::Vec3{std::sin(angle), 0.0f, std::cos(angle)} * (4.0f + 0.6f * slot);
        std::unique_ptr<Fox> fox_instance =
            Fox::create(game->fox_species_, playground_ref.world(), playground_ref.character_layer(), position, angle);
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

Game::Game(std::unique_ptr<Playground> playground, Species thrower, Species fox, Meshes meshes)
    : playground_(std::move(playground))
    , thrower_species_(std::move(thrower))
    , fox_species_(std::move(fox))
    , meshes_(std::move(meshes)) {}

Game::~Game() = default;

void Game::update(const GameInput& input, float seconds) {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point start = Clock::now();
    camera_.update(input.turn, thrower_->position());
    if (const std::optional<BallThrow> thrown =
            thrower_->update(seconds, input.thrower, camera_.yaw, camera_.direction, options_, *playground_)) {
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

// Each ball impact hits the nearest joint of the body it struck. The physics has already pushed that body part;
// hit() adds the reaction on top: the stiffness dip that makes a stagger, or the knock-down when the impulse is large
// for the body's mass (it pushes the part once more, which reads well on screen).
void Game::react_to_impacts() {
    for (const BallImpact& impact : playground_->impacts()) {
        Fox* struck_fox = nullptr;
        std::optional<NearestJoint> nearest;
        if (impact.ball_age > k_own_ball_age) {
            nearest = thrower_->body().nearest_joint(impact.point);
        }
        for (const std::unique_ptr<Fox>& fox : foxes_) {
            const std::optional<NearestJoint> joint = fox->body().nearest_joint(impact.point);
            if (joint && (!nearest || joint->distance < nearest->distance)) {
                nearest = joint;
                struck_fox = fox.get();
            }
        }
        if (!nearest || nearest->distance > k_reach) {
            continue;
        }
        if (struck_fox == nullptr) {
            thrower_->body().hit(nearest->joint, impact.impulse);
            ++stats_.thrower_hits;
            continue;
        }
        const bool was_up = struck_fox->body().is_up();
        struck_fox->hit(nearest->joint, impact.impulse);
        ++stats_.hits;
        if (was_up && !struck_fox->body().is_up()) {
            ++stats_.knock_downs;
        }
    }
}

void Game::submit(ScenePass& scene, float aspect) {
    scene.begin_frame(
        {.view_projection = camera_.view_projection(aspect), .camera_position = camera_.eye, .cell_size = 1.0f});
    scene.draw(thrower_species_.mesh, thrower_->body().skin(), k_thrower_color);
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        scene.draw(fox_species_.mesh, fox->body().skin(), k_fox_color);
    }
    playground_->balls(balls_);
    for (const BallView& ball : balls_) {
        const bool heavy = ball.kind == BallKind::Heavy;
        scene.draw(heavy ? meshes_.heavy_ball : meshes_.light_ball, {&ball.transform, 1},
                   heavy ? k_heavy_ball_color : k_light_ball_color);
    }
    const std::span<const Block> blocks = playground_->blocks();
    for (std::size_t i = 0; i < blocks.size(); ++i) {
        const math::Mat4 transform = math::to_mat4({.translation = blocks[i].center});
        scene.draw(meshes_.blocks[i], {&transform, 1}, k_block_color);
    }
    lines_.clear();
    if (thrower_->charge() > 0.0f) {
        add_throw_arc();
    }
    scene.draw_lines(lines_);
}

// Where a ball thrown now would fly (no air drag, like the simulation), until it reaches the ground.
void Game::add_throw_arc() {
    constexpr float k_step = 0.04f; // seconds
    constexpr math::Vec3 k_gravity{0.0f, -9.81f, 0.0f};
    const BallThrow aimed = thrower_->aimed_throw(BallKind::Light);
    math::Vec3 position = aimed.position;
    math::Vec3 velocity = aimed.velocity;
    for (int i = 0; i < 60 && position.y > 0.0f; ++i) {
        const math::Vec3 next = position + velocity * k_step;
        velocity += k_gravity * k_step;
        lines_.push_back({.position = position, .color = k_arc_color});
        lines_.push_back({.position = next, .color = k_arc_color});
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
