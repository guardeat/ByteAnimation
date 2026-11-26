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
#include "screenshot.hpp"

#include <bytee/core/log.hpp>
#include <bytee/samples/app.hpp>
#include <bytee/samples/character_model.hpp>
#include <bytee/samples/scene_pass.hpp>

#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <utility>

namespace anim = bytee::anim;
namespace core = bytee::core;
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

core::Result<samples::MeshId> upload(samples::ScenePass& scene, const samples::Player& player) {
    core::Result<samples::MeshId> mesh = scene.add_mesh(player.model().vertices, player.model().indices);
    if (!mesh) {
        return core::make_error(mesh.error().code(), "cannot upload '{}': {}", player.model().name,
                                mesh.error().message());
    }
    return mesh;
}

// What the window shows: the player, its mesh and the camera. Switching models replaces all three. The player refers
// to itself (it cannot move), so a switch rebuilds it in place.
struct Viewer {
    std::optional<samples::Player> player;
    samples::MeshId mesh;
    samples::OrbitCamera camera;
    std::size_t model = 0; // index into Options::models
};

// Loads another model in place of the current one. A model that does not load is logged and skipped.
core::Result<void> switch_model(Viewer& viewer, samples::App& app, const samples::ModelChoice& entry, std::size_t index,
                                core::Logger& logger) {
    anim::Result<samples::CharacterModel> next = samples::load_character_model(entry.path);
    if (!next) {
        logger.error("{}", next.error().message);
        return {};
    }
    BYTEE_TRY(app.device().wait_idle()); // the GPU may still read the old model's buffers
    viewer.player.emplace(*std::move(next));
    app.scene().clear_meshes();
    core::Result<samples::MeshId> mesh = upload(app.scene(), *viewer.player);
    if (!mesh) {
        return std::move(mesh).error();
    }
    viewer.mesh = *mesh;
    viewer.model = index;
    viewer.camera.frame(viewer.player->center(), viewer.player->size());
    logger.info("showing '{}'", viewer.player->model().name);
    return {};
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
        if (options->look_at || options->time) {
            player->set_time(options->time.value_or(0.0f));
            player->update(0.0f);
        }
        if (options->ragdoll) { // simulate in 60 Hz frames with the clip paused
            player->controls().playing = false;
            player->start_physics();
            player->knock_down();
            for (float t = 0.0f; t < *options->ragdoll; t += 1.0f / 60.0f) {
                player->update(1.0f / 60.0f);
            }
        }
        return samples::render_screenshot(*player, *options->screenshot, logger);
    }

    std::unique_ptr<samples::App> app = samples::App::create({.title = "ByteAnimation — 01_clip_player"}, logger);
    if (!app) {
        return 1;
    }
    core::Result<samples::MeshId> mesh = upload(app->scene(), *player);
    if (!mesh) {
        logger.error("{}", mesh.error().message());
        return 1;
    }
    viewer.mesh = *mesh;
    viewer.camera.frame(player->center(), player->size());
    samples::OrbitControls camera_controls;
    std::optional<std::size_t> switch_to; // picked in the panel or by automation, applied at the next update

    const int exit_code = app->run(
        {.update = [&](float seconds) -> core::Result<void> {
             if (switch_to) {
                 BYTEE_TRY(switch_model(viewer, *app, options->models[*switch_to], *switch_to, logger));
                 switch_to.reset();
             }
             camera_controls.update(viewer.camera, app->window(), seconds, player->size());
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
         .submit = [&](samples::ScenePass& scene,
                       float aspect) { samples::show_player(scene, viewer.mesh, *player, viewer.camera, aspect); }},
        options->max_frames);
    if (exit_code != 0) {
        return exit_code;
    }
    logger.info("presented {} frames", app->frames());
    return 0;
}
