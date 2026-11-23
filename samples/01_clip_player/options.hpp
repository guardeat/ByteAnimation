#pragma once

// The command line:
//   01_clip_player [model.glb] [--frames N]
//   01_clip_player [model.glb] --screenshot out.ppm [--time seconds]

#include <cstdint>
#include <expected>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace bytee::samples {

struct ModelChoice {
    std::string name;
    std::filesystem::path path;
};

struct Options {
    std::vector<ModelChoice> models;       // the models given, then the Khronos sample models found
    std::optional<uint64_t> max_frames;    // --frames: exit after N frames (automated runs)
    std::optional<std::string> screenshot; // --screenshot: render one frame offscreen to this PPM file, no window
    std::optional<float> time;             // --time: the screenshot's time into the first clip, in seconds
};

// The error is a message for the user.
[[nodiscard]] std::expected<Options, std::string> parse_options(int argc, char** argv);

} // namespace bytee::samples
