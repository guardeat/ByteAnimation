#pragma once

// A sample's command line: options with a value (`--time 2.5`), flags (`--look-at`) and positional arguments (model
// files). Every sample accepts the common options (--frames, --screenshot, --time); it declares its own on top, and an
// undeclared option is an error.
//
//   std::expected<CommandLine, std::string> line = CommandLine::parse(argc, argv, {.flags = {"--look-at"}});
//   std::expected<CommonOptions, std::string> common = common_options(*line);

#include <cstdint>
#include <expected>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::samples {

// The sample's own options, besides the common ones.
struct CommandLineDesc {
    std::initializer_list<std::string_view> value_options;
    std::initializer_list<std::string_view> flags;
};

class CommandLine {
private:
    struct Value {
        std::string_view option;
        std::string_view text;
    };

    std::vector<Value> values_;
    std::vector<std::string_view> flags_;
    std::vector<std::string_view> positional_;

public:
    // Errors are messages for the user. The arguments must outlive the command line.
    [[nodiscard]] static std::expected<CommandLine, std::string> parse(int argc, char** argv,
                                                                       const CommandLineDesc& desc = {});

    [[nodiscard]] bool flag(std::string_view name) const;
    [[nodiscard]] std::optional<std::string_view> text(std::string_view option) const;
    [[nodiscard]] std::expected<std::optional<float>, std::string> number(std::string_view option) const;
    [[nodiscard]] std::expected<std::optional<std::uint64_t>, std::string> count(std::string_view option) const;
    // The arguments that are neither options nor their values, in order.
    [[nodiscard]] std::span<const std::string_view> positional() const noexcept { return positional_; }
};

struct CommonOptions {
    std::optional<std::uint64_t> max_frames; // --frames: exit after N frames (automated runs)
    std::optional<std::string> screenshot;   // --screenshot: render one frame offscreen to this PPM file, no window
    std::optional<float> time;               // --time: seconds into the sample the screenshot shows
};

[[nodiscard]] std::expected<CommonOptions, std::string> common_options(const CommandLine& line);

} // namespace bytee::samples
