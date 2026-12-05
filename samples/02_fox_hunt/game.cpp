#include "game.hpp"

#include <bytee/samples/ground.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <utility>

namespace bytee::samples {

namespace {

constexpr float k_reload_time = 0.3f;    // seconds between shots
constexpr float k_range = 60.0f;         // meters
constexpr float k_bullet_push = 6.0f;    // m/s the bullet gives the whole fox
constexpr float k_startle_radius = 8.0f; // meters around a shot's end
constexpr float k_remove_after = 6.0f;   // seconds a dead fox lies before it goes
constexpr float k_tracer_life = 0.12f;   // seconds
constexpr float k_fox_mass = 6.0f;       // kg
constexpr math::Vec4 k_tracer_color{1.0f, 0.85f, 0.3f, 1.0f};
constexpr math::Vec4 k_gun_color{0.12f, 0.12f, 0.14f, 1.0f};

} // namespace

anim::Result<std::unique_ptr<Game>> Game::create(const std::filesystem::path& assets, ScenePass& scene) {
    anim::Result<Species> hunter =
        load_species(assets / "CesiumMan.glb", scene, {.height = 1.75f, .albedo = {0.35f, 0.45f, 0.30f, 1.0f}});
    anim::Result<Species> fox =
        load_species(assets / "Fox.glb", scene,
                     {.height = 0.6f, .mass = k_fox_mass, .ragdoll = true, .albedo = {0.85f, 0.42f, 0.12f, 1.0f}});
    if (!hunter || !fox) {
        return std::unexpected{!hunter ? std::move(hunter).error() : std::move(fox).error()};
    }
    core::Result<MeshId> gun = scene.add_mesh(make_box({0.03f, 0.045f, 0.34f}));
    if (!gun) {
        return anim::make_error(anim::ErrorCode::InvalidData, "cannot upload the gun: {}", gun.error().message());
    }
    auto game = std::make_unique<Game>(*std::move(hunter), *std::move(fox), *gun);
    if (const physics::Result<physics::BodyId> ground = add_ground(game->world_); !ground) {
        return anim::make_error(anim::ErrorCode::CapacityExceeded, "no ground: {}", ground.error().message);
    }
    return game;
}

Game::Game(Species hunter, Species fox, MeshId gun)
    : hunter_species_(std::move(hunter))
    , fox_species_(std::move(fox))
    , gun_mesh_(gun)
    , hunter_(hunter_species_) {
    spawn_foxes();
    camera_.update({}, hunter_.position());
}

void Game::update(const GameInput& input, float seconds) {
    using Clock = std::chrono::steady_clock;
    const auto milliseconds = [](Clock::time_point from, Clock::time_point to) {
        return std::chrono::duration<double, std::milli>(to - from).count();
    };
    const Clock::time_point start = Clock::now();
    stats_.seconds += seconds;
    camera_.update(input.turn, hunter_.position());
    hunter_.update(seconds, input.move, camera_.yaw, camera_.direction);
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        fox->update(seconds, hunter_.position(), random_);
    }
    const Clock::time_point animated = Clock::now();
    stepper_.advance(world_, seconds);
    const Clock::time_point simulated = Clock::now();
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        fox->finish();
    }

    reload_ = std::max(reload_ - seconds, 0.0f);
    if (input.fire && reload_ <= 0.0f) {
        fire();
    }
    for (Tracer& tracer : tracers_) {
        tracer.age += seconds;
    }
    std::erase_if(tracers_, [](const Tracer& tracer) { return tracer.age > k_tracer_life; });
    std::erase_if(foxes_, [](const std::unique_ptr<Fox>& fox) { return fox->seconds_dead() > k_remove_after; });
    const Clock::time_point respawn = Clock::now();
    spawn_foxes();
    const Clock::time_point end = Clock::now();
    stats_.last = {.animation = milliseconds(start, animated) + milliseconds(simulated, respawn),
                   .physics = milliseconds(animated, simulated),
                   .spawning = milliseconds(respawn, end)};
    if (stats_.last.total() > stats_.worst.total()) {
        stats_.worst = stats_.last;
    }
    stats_.bodies = world_.body_count();
    stats_.foxes = static_cast<std::size_t>(
        std::ranges::count_if(foxes_, [](const std::unique_ptr<Fox>& fox) { return fox->mood() != FoxMood::Dead; }));
}

// A ray from the camera through the crosshair: the first fox bone it passes picks the target. The tracer starts at
// the gun's muzzle.
void Game::fire() {
    reload_ = k_reload_time;
    ++stats_.shots;
    const math::Vec3 origin = camera_.eye + camera_.direction * camera_.distance; // from the hunter, not behind him
    Fox* target = nullptr;
    FoxHit hit{.distance = k_range};
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        const std::optional<FoxHit> candidate = fox->intersect(origin, camera_.direction);
        if (candidate && candidate->distance < hit.distance) {
            target = fox.get();
            hit = *candidate;
        }
    }
    const math::Vec3 end = origin + camera_.direction * hit.distance;
    tracers_.push_back({.from = hunter_.muzzle(), .to = end});
    if (target != nullptr && target->mood() != FoxMood::Dead) {
        target->shoot(hit.joint, camera_.direction * (k_bullet_push * k_fox_mass));
        ++stats_.kills;
    }
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        if (math::distance(fox->position(), end) < k_startle_radius) {
            fox->startle(end);
        }
    }
}

// Keeps k_fox_count foxes alive: new ones appear at the edge of the field, away from the hunter.
void Game::spawn_foxes() {
    std::uniform_real_distribution<float> angle{0.0f, 2.0f * std::numbers::pi_v<float>};
    while (stats_.foxes < k_fox_count && foxes_.size() < k_fox_count + 4) {
        math::Vec3 position;
        do {
            const float a = angle(random_);
            position = math::Vec3{std::sin(a), 0.0f, std::cos(a)} * (0.85f * Fox::k_field_radius);
        } while (math::distance(position, hunter_.position()) < 10.0f);
        foxes_.push_back(std::make_unique<Fox>(fox_species_, world_, position, angle(random_), random_));
        ++stats_.foxes;
    }
}

GameInput Game::autopilot() const noexcept {
    const Fox* nearest = nullptr;
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        if (fox->mood() != FoxMood::Dead &&
            (nearest == nullptr || math::distance(fox->position(), hunter_.position()) <
                                       math::distance(nearest->position(), hunter_.position()))) {
            nearest = fox.get();
        }
    }
    if (nearest == nullptr) {
        return {};
    }
    const math::Vec3 to = math::normalize(nearest->center() - camera_.eye);
    const float yaw = std::atan2(to.x, to.z);
    const float pitch = -std::asin(std::clamp(to.y, -1.0f, 1.0f));
    const math::Vec2 turn{std::clamp(math::wrap_angle(camera_.yaw - yaw), -0.08f, 0.08f),
                          std::clamp(pitch - camera_.pitch, -0.05f, 0.05f)};
    const bool on_target = std::abs(math::wrap_angle(camera_.yaw - yaw)) < 0.02f;
    return {.move = {.move = {0.0f, on_target ? 0.0f : 0.4f}}, .turn = turn, .fire = on_target};
}

void Game::submit(ScenePass& scene, float aspect) {
    scene.begin_frame({.view_projection = camera_.view_projection(aspect), .camera_position = camera_.eye});
    scene.draw(hunter_species_.mesh, hunter_.skin(), hunter_species_.albedo);
    const math::Mat4 gun = hunter_.gun();
    scene.draw(gun_mesh_, {&gun, 1}, k_gun_color);
    for (const std::unique_ptr<Fox>& fox : foxes_) {
        scene.draw(fox_species_.mesh, fox->skin(), fox_species_.albedo);
    }
    lines_.clear();
    for (const Tracer& tracer : tracers_) {
        const math::Vec4 color{k_tracer_color.x, k_tracer_color.y, k_tracer_color.z, 1.0f - tracer.age / k_tracer_life};
        lines_.push_back({tracer.from, color});
        lines_.push_back({tracer.to, color});
    }
    scene.draw_lines(lines_);
}

} // namespace bytee::samples
