#pragma once

// Small glTF 2.0 files for importer tests: a scene description becomes a .gltf (JSON with one embedded base64
// buffer), written to the test build directory (BYTEE_ANIM_TEST_OUTPUT_DIR).

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::tests::gltf {

struct Node {
    std::optional<std::string> name; // omitted from the file when empty
    std::vector<std::size_t> children;
};

// One channel and its own sampler. Components per key follow from the sizes: values.size() / times.size()
// (divided by 3 more for CUBICSPLINE, whose keys hold in-tangent, value, out-tangent).
struct Channel {
    std::size_t node = 0;
    std::string_view path = "translation";
    std::string_view interpolation = "LINEAR";
    std::vector<float> times;
    std::vector<float> values;
};

struct Animation {
    std::optional<std::string> name;
    std::vector<Channel> channels;
};

struct Scene {
    std::vector<Node> nodes;
    std::optional<std::vector<std::size_t>> skin_joints; // one skin with these joints (no inverse bind matrices)
    std::vector<Animation> animations;
};

namespace detail {

inline std::string base64(std::span<const std::uint8_t> bytes) {
    static constexpr std::string_view k_digits = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string text;
    for (std::size_t i = 0; i < bytes.size(); i += 3) {
        const std::size_t count = std::min<std::size_t>(3, bytes.size() - i);
        std::uint32_t group = 0;
        for (std::size_t b = 0; b < 3; ++b) {
            group = (group << 8) | (b < count ? bytes[i + b] : 0u);
        }
        for (std::size_t d = 0; d < 4; ++d) {
            text += d <= count ? k_digits[(group >> (18 - 6 * d)) & 63u] : '=';
        }
    }
    return text;
}

inline std::string_view accessor_type(std::size_t components) {
    static constexpr std::array<std::string_view, 5> k_types{"?", "SCALAR", "VEC2", "VEC3", "VEC4"};
    return components < k_types.size() ? k_types[components] : "?";
}

// One buffer holding every accessor, each in its own buffer view.
class Buffer {
private:
    std::vector<std::uint8_t> bytes_;
    std::vector<std::string> views_;
    std::vector<std::string> accessors_;

public:
    // The accessor index of `values`, `count` elements of `components` floats; times also get min / max.
    std::size_t add(std::span<const float> values, std::size_t count, bool with_bounds) {
        const std::size_t offset = bytes_.size();
        bytes_.resize(offset + values.size_bytes());
        std::memcpy(bytes_.data() + offset, values.data(), values.size_bytes());
        views_.push_back(std::format(R"({{"buffer":0,"byteOffset":{},"byteLength":{}}})", offset, values.size_bytes()));
        const std::size_t components = count > 0 ? values.size() / count : 1;
        std::string bounds;
        if (with_bounds && !values.empty()) {
            bounds = std::format(R"(,"min":[{}],"max":[{}])", values.front(), values.back());
        }
        accessors_.push_back(std::format(R"({{"bufferView":{},"componentType":5126,"count":{},"type":"{}"{}}})",
                                         views_.size() - 1, count, accessor_type(components), bounds));
        return accessors_.size() - 1;
    }

    std::string json() const {
        std::string text =
            std::format(R"("buffers":[{{"byteLength":{},"uri":"data:application/octet-stream;base64,{}"}}])",
                        bytes_.size(), base64(bytes_));
        text += R"(,"bufferViews":[)" + join(views_) + "]";
        return text + R"(,"accessors":[)" + join(accessors_) + "]";
    }

    static std::string join(std::span<const std::string> items) {
        std::string text;
        for (const std::string& item : items) {
            text += (text.empty() ? "" : ",") + item;
        }
        return text;
    }
};

inline std::string node_json(const Node& node) {
    std::string text = "{";
    if (node.name) {
        text += std::format(R"("name":"{}")", *node.name);
    }
    if (!node.children.empty()) {
        std::string children;
        for (const std::size_t child : node.children) {
            children += std::format("{}{}", children.empty() ? "" : ",", child);
        }
        text += std::format(R"({}"children":[{}])", node.name ? "," : "", children);
    }
    return text + "}";
}

inline std::string animation_json(const Animation& animation, Buffer& buffer) {
    std::vector<std::string> channels;
    std::vector<std::string> samplers;
    for (const Channel& channel : animation.channels) {
        const std::size_t keys =
            channel.interpolation == "CUBICSPLINE" ? channel.times.size() * 3 : channel.times.size();
        const std::size_t input = buffer.add(channel.times, channel.times.size(), true);
        const std::size_t output = buffer.add(channel.values, keys, false);
        samplers.push_back(
            std::format(R"({{"input":{},"output":{},"interpolation":"{}"}})", input, output, channel.interpolation));
        channels.push_back(std::format(R"({{"sampler":{},"target":{{"node":{},"path":"{}"}}}})", samplers.size() - 1,
                                       channel.node, channel.path));
    }
    const std::string name = animation.name ? std::format(R"("name":"{}",)", *animation.name) : std::string{};
    return std::format(R"({{{}"channels":[{}],"samplers":[{}]}})", name, Buffer::join(channels),
                       Buffer::join(samplers));
}

} // namespace detail

inline std::string to_json(const Scene& scene) {
    std::vector<std::string> nodes;
    for (const Node& node : scene.nodes) {
        nodes.push_back(detail::node_json(node));
    }
    std::string text = R"({"asset":{"version":"2.0"},"nodes":[)" + detail::Buffer::join(nodes) + "]";
    if (scene.skin_joints) {
        std::string joints;
        for (const std::size_t joint : *scene.skin_joints) {
            joints += std::format("{}{}", joints.empty() ? "" : ",", joint);
        }
        text += std::format(R"(,"skins":[{{"joints":[{}]}}])", joints);
    }
    detail::Buffer buffer;
    std::vector<std::string> animations;
    for (const Animation& animation : scene.animations) {
        animations.push_back(detail::animation_json(animation, buffer));
    }
    if (!animations.empty()) {
        text += R"(,"animations":[)" + detail::Buffer::join(animations) + "]," + buffer.json();
    }
    return text + "}";
}

// Writes `text` to `file_name` in the test build directory; returns its path.
inline std::filesystem::path write_file(std::string_view file_name, std::string_view text) {
    const std::filesystem::path path = std::filesystem::path{BYTEE_ANIM_TEST_OUTPUT_DIR} / "gltf" / file_name;
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file{path, std::ios::binary | std::ios::trunc};
    file.write(text.data(), static_cast<std::streamsize>(text.size()));
    REQUIRE_MESSAGE(file.good(), "cannot write " << path.string());
    return path;
}

inline std::filesystem::path write_gltf(std::string_view file_name, const Scene& scene) {
    return write_file(file_name, to_json(scene));
}

} // namespace bytee::tests::gltf
