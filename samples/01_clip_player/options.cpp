#include "options.hpp"

#include "frame_limit.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <format>
#include <span>
#include <string_view>

namespace bytee::samples {

namespace {

constexpr std::array<std::string_view, 5> k_value_options = {"--frames", "--screenshot", "--time", "--ragdoll",
                                                             "--stiffness"};
constexpr std::array<std::string_view, 1> k_flag_options = {"--look-at"};

bool has_flag(int argc, char** argv, std::string_view name) {
    return std::ranges::any_of(std::span{argv + 1, static_cast<std::size_t>(std::max(argc - 1, 0))},
                               [name](const char* argument) { return argument == name; });
}

std::optional<std::string_view> option_value(int argc, char** argv, std::string_view name) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (argv[i] == name) {
            return std::string_view{argv[i + 1]};
        }
    }
    return std::nullopt;
}

// strtof: floating-point from_chars needs macOS 26 with libc++.
std::optional<float> parse_float(std::string_view text) {
    const std::string terminated{text};
    char* end = nullptr;
    const float value = std::strtof(terminated.c_str(), &end);
    if (terminated.empty() || end != terminated.c_str() + terminated.size()) {
        return std::nullopt;
    }
    return value;
}

// The arguments that are not options or option values, then the Khronos sample models that were downloaded.
std::vector<ModelChoice> find_models(int argc, char** argv) {
    std::vector<ModelChoice> models;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument{argv[i]};
        if (std::ranges::find(k_value_options, argument) != k_value_options.end()) {
            ++i; // skip the value
            continue;
        }
        if (std::ranges::find(k_flag_options, argument) != k_flag_options.end()) {
            continue;
        }
        const std::filesystem::path path{argument};
        models.push_back({path.stem().string(), path});
    }
    for (const char* name : {"CesiumMan", "Fox", "RiggedFigure", "RiggedSimple"}) {
        const std::filesystem::path path =
            std::filesystem::path{BYTEE_ANIM_SAMPLE_ASSETS} / (std::string{name} + ".glb");
        if (std::filesystem::exists(path)) {
            models.push_back({name, path});
        }
    }
    return models;
}

} // namespace

std::expected<Options, std::string> parse_options(int argc, char** argv) {
    Options options{.models = find_models(argc, argv),
                    .max_frames = frame_limit(argc, argv),
                    .look_at = has_flag(argc, argv, "--look-at")};
    if (options.models.empty()) {
        return std::unexpected{"no models: pass a .glb file, or build the tests' model downloads first"};
    }
    if (const std::optional<std::string_view> output = option_value(argc, argv, "--screenshot")) {
        options.screenshot = std::string{*output};
    }
    if (const std::optional<std::string_view> time = option_value(argc, argv, "--time")) {
        options.time = parse_float(*time);
        if (!options.time) {
            return std::unexpected{std::format("--time needs a number of seconds, not '{}'", *time)};
        }
    }
    if (const std::optional<std::string_view> seconds = option_value(argc, argv, "--ragdoll")) {
        options.ragdoll = parse_float(*seconds);
        if (!options.ragdoll) {
            return std::unexpected{std::format("--ragdoll needs a number of seconds, not '{}'", *seconds)};
        }
    }
    if (const std::optional<std::string_view> stiffness = option_value(argc, argv, "--stiffness")) {
        options.stiffness = parse_float(*stiffness);
        if (!options.stiffness || *options.stiffness < 0.0f || *options.stiffness > 1.0f) {
            return std::unexpected{std::format("--stiffness needs a number in [0, 1], not '{}'", *stiffness)};
        }
    }
    return options;
}

} // namespace bytee::samples
