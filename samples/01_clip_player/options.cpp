#include "options.hpp"

#include <bytee/samples/command_line.hpp>
#include <bytee/samples/executable_path.hpp>

#include <format>
#include <string_view>

namespace bytee::samples {

namespace {

// The model files given, then the Khronos sample models that were downloaded.
std::vector<ModelChoice> find_models(std::span<const std::string_view> files) {
    std::vector<ModelChoice> models;
    for (const std::string_view file : files) {
        const std::filesystem::path path{file};
        models.push_back({path.stem().string(), path});
    }
    const std::filesystem::path assets = beside_executable(BYTEE_ANIM_SAMPLE_ASSETS);
    for (const char* name : {"CesiumMan", "Fox", "RiggedFigure", "RiggedSimple"}) {
        const std::filesystem::path path = assets / (std::string{name} + ".glb");
        if (std::filesystem::exists(path)) {
            models.push_back({name, path});
        }
    }
    return models;
}

} // namespace

std::expected<Options, std::string> parse_options(int argc, char** argv) {
    const std::expected<CommandLine, std::string> line =
        CommandLine::parse(argc, argv, {.value_options = {"--ragdoll", "--stiffness"}, .flags = {"--look-at"}});
    if (!line) {
        return std::unexpected{line.error()};
    }
    std::expected<CommonOptions, std::string> common = common_options(*line);
    if (!common) {
        return std::unexpected{std::move(common).error()};
    }
    const std::expected<std::optional<float>, std::string> ragdoll = line->number("--ragdoll");
    const std::expected<std::optional<float>, std::string> stiffness = line->number("--stiffness");
    if (!ragdoll || !stiffness) {
        return std::unexpected{!ragdoll ? ragdoll.error() : stiffness.error()};
    }
    if (*stiffness && (**stiffness < 0.0f || **stiffness > 1.0f)) {
        return std::unexpected{std::format("--stiffness needs a number in [0, 1], not {}", **stiffness)};
    }
    Options options{.models = find_models(line->positional()),
                    .max_frames = common->max_frames,
                    .screenshot = std::move(common->screenshot),
                    .time = common->time,
                    .look_at = line->flag("--look-at"),
                    .ragdoll = *ragdoll,
                    .stiffness = *stiffness};
    if (options.models.empty()) {
        return std::unexpected{"no models: pass a .glb file, or build the tests' model downloads first"};
    }
    return options;
}

} // namespace bytee::samples
