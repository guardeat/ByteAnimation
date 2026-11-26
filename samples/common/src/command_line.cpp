#include <bytee/samples/command_line.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdlib>
#include <format>
#include <system_error>
#include <utility>

namespace bytee::samples {

namespace {

constexpr std::array<std::string_view, 3> k_common_value_options = {"--frames", "--screenshot", "--time"};

bool contains(std::span<const std::string_view> names, std::string_view name) {
    return std::ranges::find(names, name) != names.end();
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

} // namespace

std::expected<CommandLine, std::string> CommandLine::parse(int argc, char** argv, const CommandLineDesc& desc) {
    const std::span<const std::string_view> value_options{desc.value_options.begin(), desc.value_options.size()};
    const std::span<const std::string_view> flags{desc.flags.begin(), desc.flags.size()};
    CommandLine line;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument{argv[i]};
        if (contains(k_common_value_options, argument) || contains(value_options, argument)) {
            if (i + 1 >= argc) {
                return std::unexpected{std::format("{} needs a value", argument)};
            }
            line.values_.push_back({.option = argument, .text = argv[++i]});
        } else if (contains(flags, argument)) {
            line.flags_.push_back(argument);
        } else if (argument.starts_with("--")) {
            return std::unexpected{std::format("unknown option '{}'", argument)};
        } else {
            line.positional_.push_back(argument);
        }
    }
    return line;
}

bool CommandLine::flag(std::string_view name) const {
    return contains(flags_, name);
}

// The last occurrence wins, as in most command-line tools.
std::optional<std::string_view> CommandLine::text(std::string_view option) const {
    const auto found = std::ranges::find(values_.rbegin(), values_.rend(), option, &Value::option);
    if (found == values_.rend()) {
        return std::nullopt;
    }
    return found->text;
}

std::expected<std::optional<float>, std::string> CommandLine::number(std::string_view option) const {
    const std::optional<std::string_view> value = text(option);
    if (!value) {
        return std::nullopt;
    }
    const std::optional<float> parsed = parse_float(*value);
    if (!parsed) {
        return std::unexpected{std::format("{} needs a number, not '{}'", option, *value)};
    }
    return parsed;
}

std::expected<std::optional<std::uint64_t>, std::string> CommandLine::count(std::string_view option) const {
    const std::optional<std::string_view> value = text(option);
    if (!value) {
        return std::nullopt;
    }
    std::uint64_t parsed = 0;
    const std::from_chars_result result = std::from_chars(value->data(), value->data() + value->size(), parsed);
    if (result.ec != std::errc{} || result.ptr != value->data() + value->size()) {
        return std::unexpected{std::format("{} needs a count, not '{}'", option, *value)};
    }
    return parsed;
}

std::expected<CommonOptions, std::string> common_options(const CommandLine& line) {
    CommonOptions options;
    if (std::expected<std::optional<std::uint64_t>, std::string> frames = line.count("--frames"); frames) {
        options.max_frames = *frames;
    } else {
        return std::unexpected{std::move(frames).error()};
    }
    if (const std::optional<std::string_view> path = line.text("--screenshot")) {
        options.screenshot = std::string{*path};
    }
    if (std::expected<std::optional<float>, std::string> time = line.number("--time"); time) {
        options.time = *time;
    } else {
        return std::unexpected{std::move(time).error()};
    }
    return options;
}

} // namespace bytee::samples
