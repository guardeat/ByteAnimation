// Plays the clips of a skinned glTF character: GPU skinning, the skeleton drawn on top (colored by stiffness) and an
// ImGui timeline. Drag with the left mouse button to orbit, W / S to zoom.
//   01_clip_player [model.glb] [--frames N]   (default: the Khronos sample models; --frames: exit after N frames,
//                                              automated runs also switch models and clips)
//   01_clip_player [model.glb] --screenshot out.ppm [--time seconds]   (no window: renders the first model's first
//                                              clip at that time, 1280x800, and writes the image)
//
// This file: setup and the frame loop. The animation lives in Player (player.hpp), the panel in player_ui.hpp.

#include "options.hpp"
#include "orbit_camera.hpp"
#include "player.hpp"
#include "player_ui.hpp"

#include <bytee/core/log.hpp>
#include <bytee/samples/app.hpp>
#include <bytee/samples/character_model.hpp>
#include <bytee/samples/gpu.hpp>
#include <bytee/samples/offscreen.hpp>
#include <bytee/samples/upload.hpp>

#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <utility>

namespace anim = bytee::anim;
namespace core = bytee::core;
namespace render = bytee::render;
namespace samples = bytee::samples;

namespace {

// Automated runs orbit, show the second model a third of the way in, turn on the look-at goal halfway, blend the last
// clip with the first (synced) two thirds of the way in, and knock the character down five sixths of the way.
// Returns the model to switch to, if it is time.
std::optional<std::size_t> automate(samples::Player& player, samples::OrbitCamera& camera, uint64_t frame,
                                    uint64_t max_frames, std::size_t model_count) {
    camera.yaw += 0.01f;
    if (frame == 2 * max_frames / 3 && player.clip_count() > 1) {
        player.play(player.clip_count() - 1, 0);
    }
    if (frame == max_frames / 2) {
        player.controls().look_at = true;
    }
    if (frame == 5 * max_frames / 6) {
        player.start_physics();
        player.knock_down();
    }
    if (frame == max_frames / 3 && model_count > 1) {
        return 1;
    }
    return std::nullopt;
}

anim::Result<samples::PlayerLook> upload(render::Assets& assets, const samples::Player& player) {
    anim::Result<render::MeshId> mesh = samples::uploaded(assets.add_mesh(player.model().mesh), player.model().name);
    anim::Result<render::MaterialId> clay =
        samples::uploaded(assets.add_material({.base_color = {0.80f, 0.62f, 0.48f}}), "the clay material");
    if (!mesh || !clay) {
        return std::unexpected{!mesh ? std::move(mesh).error() : std::move(clay).error()};
    }
    return samples::PlayerLook{.mesh = *mesh, .material = *clay};
}

// What is shown: the player, how it looks and from where. Switching models replaces all three. The player refers to
// itself (it cannot move), so a switch rebuilds it in place.
struct Viewer {
    std::optional<samples::Player> player;
    samples::PlayerLook look;
    samples::OrbitCamera camera;
    std::size_t model = 0; // index into Options::models
};

anim::Result<void> show_current_player(Viewer& viewer, render::Assets& assets) {
    anim::Result<samples::PlayerLook> look = upload(assets, *viewer.player);
    if (!look) {
        return std::unexpected{std::move(look).error()};
    }
    viewer.look = *look;
    viewer.camera.frame(viewer.player->center(), viewer.player->size());
    return {};
}

// Loads another model in place of the current one. A model that does not load is logged and skipped.
core::Result<void> switch_model(Viewer& viewer, render::Assets& assets, const samples::ModelChoice& entry,
                                std::size_t index, core::Logger& logger) {
    anim::Result<samples::CharacterModel> next = samples::load_character_model(entry.path);
    if (!next) {
        logger.error("{}", next.error().message);
        return {};
    }
    viewer.player.emplace(*std::move(next));
    assets.remove(viewer.look.mesh);
    assets.remove(viewer.look.material);
    if (anim::Result<void> shown = show_current_player(viewer, assets); !shown) {
        return core::make_error(core::ErrorCode::Unknown, "{}", shown.error().message);
    }
    viewer.model = index;
    logger.info("showing '{}'", viewer.player->model().name);
    return {};
}

// The player as the options want it, without a window; one frame is rendered to `path`.
int screenshot(Viewer& viewer, const samples::Options& options, const std::string& path, core::Logger& logger) {
    samples::Player& player = *viewer.player;
    if (options.look_at || options.time) {
        player.set_time(options.time.value_or(0.0f));
        player.update(0.0f);
    }
    if (options.ragdoll) { // simulate in 60 Hz frames with the clip paused
        player.controls().playing = false;
        player.start_physics();
        player.knock_down();
        for (float t = 0.0f; t < *options.ragdoll; t += 1.0f / 60.0f) {
            player.update(1.0f / 60.0f);
        }
    }
    std::optional<samples::Gpu> gpu = samples::create_gpu(logger);
    if (!gpu) {
        return 1;
    }
    std::optional<render::Renderer> renderer = samples::create_offscreen_renderer(gpu->device, logger);
    if (!renderer) {
        return 1;
    }
    const anim::Result<samples::Backdrop> backdrop = samples::Backdrop::create(renderer->assets());
    const anim::Result<void> shown = show_current_player(viewer, renderer->assets());
    if (!backdrop || !shown) {
        logger.error("{}", (!backdrop ? backdrop.error() : shown.error()).message);
        return 1;
    }
    render::Frame frame;
    const render::Camera camera = samples::show_player(frame, *backdrop, viewer.look, player, viewer.camera);
    if (core::Result<void> written = samples::render_to_ppm(gpu->device, *renderer, frame, camera, path); !written) {
        logger.error("screenshot failed: {}", written.error().message());
        return 1;
    }
    logger.info("rendered '{}' at {:.3f} s -> {}", player.model().name, static_cast<double>(player.time()), path);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    core::ConsoleLogSink sink;
    core::Logger logger{sink, core::LogLevel::Info};
    const std::expected<samples::Options, std::string> options = samples::parse_options(argc, argv);
    if (!options) {
        logger.error("{}", options.error());
        return 1;
    }
    anim::Result<samples::CharacterModel> loaded = samples::load_character_model(options->models[0].path);
    if (!loaded) {
        logger.error("{}", loaded.error().message);
        return 1;
    }
    Viewer viewer;
    std::optional<samples::Player>& player = viewer.player;
    player.emplace(*std::move(loaded));

    player->controls().look_at = options->look_at;
    player->controls().stiffness_scale = options->stiffness.value_or(1.0f);
    if (options->screenshot) {
        return screenshot(viewer, *options, *options->screenshot, logger);
    }

    std::unique_ptr<samples::App> app = samples::App::create({.title = "ByteAnimation — 01_clip_player"}, logger);
    if (!app) {
        return 1;
    }
    const anim::Result<samples::Backdrop> backdrop = samples::Backdrop::create(app->assets());
    const anim::Result<void> shown = show_current_player(viewer, app->assets());
    if (!backdrop || !shown) {
        logger.error("{}", (!backdrop ? backdrop.error() : shown.error()).message);
        return 1;
    }
    std::optional<std::size_t> switch_to; // picked in the panel or by automation, applied at the next update

    const int exit_code = app->run(
        {.update = [&](float seconds) -> core::Result<void> {
             if (switch_to) {
                 BYTEE_TRY(switch_model(viewer, app->assets(), options->models[*switch_to], *switch_to, logger));
                 switch_to.reset();
             }
             samples::control(viewer.camera, app->input(), seconds, player->size());
             if (options->max_frames) {
                 switch_to =
                     automate(*player, viewer.camera, app->frames(), *options->max_frames, options->models.size());
             }
             player->update(seconds);
             return {};
         },
         .build_ui =
             [&] {
                 if (const std::optional<std::size_t> picked =
                         samples::build_player_ui(*player, options->models, viewer.model)) {
                     switch_to = picked;
                 }
             },
         .show =
             [&](render::Frame& frame) {
                 return samples::show_player(frame, *backdrop, viewer.look, *player, viewer.camera);
             }},
        options->max_frames);
    if (exit_code != 0) {
        return exit_code;
    }
    logger.info("presented {} frames", app->frames());
    return 0;
}
