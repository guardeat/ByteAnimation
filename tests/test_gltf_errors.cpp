// gltf.hpp: invalid, corrupt and unreadable files are errors that name the file and the problem.

#include "support/gltf_files.hpp"

#include <bytee/anim/gltf.hpp>

#include <doctest/doctest.h>

#include <filesystem>
#include <format>
#include <iterator>
#include <string>
#include <string_view>

namespace anim = bytee::anim;
namespace gltf = bytee::tests::gltf;

namespace {

// One root joint "root" with one animation "move" of `channel`.
gltf::Scene animated_root(gltf::Channel channel) {
    return {.nodes = {{.name = "root"}}, .animations = {{.name = "move", .channels = {std::move(channel)}}}};
}

const gltf::Channel k_valid_channel{.times = {0, 1}, .values = {0, 0, 0, 1, 0, 0}};

// `text` with its first `from` replaced by `to` (which must be there).
std::string replaced(std::string text, std::string_view from, std::string_view to) {
    const std::size_t at = text.find(from);
    REQUIRE_MESSAGE(at != std::string::npos, "'" << std::string{from} << "' not found");
    return text.replace(at, from.size(), to);
}

// Imports `path`, which must fail with `code`; returns the message.
std::string import_error(const std::filesystem::path& path, anim::ErrorCode code) {
    const anim::Result<anim::GltfAsset> asset = anim::import_gltf(path, {.detect_contacts = false});
    REQUIRE_FALSE(asset.has_value());
    CHECK(asset.error().code == code);
    return asset.error().message;
}

} // namespace

TEST_CASE("Files that are not glTF are invalid data") {
    const std::filesystem::path path = gltf::write_file("not_gltf.gltf", "hello, I am not a model");
    CHECK(import_error(path, anim::ErrorCode::InvalidData) ==
          std::format("cannot load '{}': invalid JSON", path.string()));
}

TEST_CASE("Truncated files are invalid data") {
    const std::string json = gltf::to_json(animated_root(k_valid_channel));
    const std::filesystem::path path = gltf::write_file("truncated.gltf", json.substr(0, json.size() / 2));
    CHECK(import_error(path, anim::ErrorCode::InvalidData) ==
          std::format("cannot load '{}': invalid JSON", path.string()));

    // A binary glTF cut short: its header and JSON chunk header promise 4000 bytes of JSON, none follow.
    const std::string bytes{"glTF\x02\0\0\0\xA0\x0F\0\0" // magic, version 2, total length 4000 (little-endian)
                            "\xA0\x0F\0\0JSON",          // chunk length 4000, chunk type
                            20};
    const std::filesystem::path glb = gltf::write_file("truncated.glb", bytes);
    CHECK(import_error(glb, anim::ErrorCode::InvalidData) ==
          std::format("cannot load '{}': data too short", glb.string()));
}

TEST_CASE("Missing buffers are an i/o error") {
    const std::string json = gltf::to_json(animated_root(k_valid_channel));
    const std::string uri = R"("uri":"data:application/octet-stream;base64,)";
    const std::size_t start = json.find(uri);
    REQUIRE(start != std::string::npos);
    const std::size_t end = json.find('"', start + uri.size());
    const std::filesystem::path path =
        gltf::write_file("missing_buffer.gltf", json.substr(0, start) + R"("uri":"missing.bin)" + json.substr(end));
    CHECK(import_error(path, anim::ErrorCode::Io) ==
          std::format("cannot load the buffers of '{}': file not found", path.string()));
}

TEST_CASE("Accessors reaching past their buffer view are invalid glTF") {
    const std::string json = gltf::to_json(animated_root(k_valid_channel));
    const std::filesystem::path path =
        gltf::write_file("bad_accessor.gltf", replaced(json, R"("count":2)", R"("count":200)"));
    CHECK(import_error(path, anim::ErrorCode::InvalidData) ==
          std::format("'{}' is not valid glTF: data too short", path.string()));
}

TEST_CASE("Channels with the wrong accessor type are unreadable") {
    // Rotations need four components; these keys have three.
    const std::filesystem::path path = gltf::write_gltf(
        "rotation_vec3.gltf", animated_root({.path = "rotation", .times = {0, 1}, .values = {0, 0, 0, 1, 0, 0}}));
    CHECK(import_error(path, anim::ErrorCode::InvalidData) ==
          std::format("'{}': animation 'move' has an unreadable channel 0", path.string()));
}

TEST_CASE("Cubic-spline channels without tangents are invalid") {
    // CUBICSPLINE needs three outputs per key; this one has one.
    std::string json = gltf::to_json(animated_root(k_valid_channel));
    json = replaced(json, "LINEAR", "CUBICSPLINE");
    const std::filesystem::path path = gltf::write_file("cubic_without_tangents.gltf", json);
    CHECK(import_error(path, anim::ErrorCode::InvalidData) ==
          std::format("'{}' is not valid glTF: invalid glTF", path.string()));
}

TEST_CASE("Keys the clip builder rejects name the file and the animation") {
    const std::filesystem::path decreasing =
        gltf::write_gltf("decreasing_times.gltf", animated_root({.times = {1, 0}, .values = {0, 0, 0, 1, 0, 0}}));
    CHECK(import_error(decreasing, anim::ErrorCode::InvalidData)
              .starts_with(std::format("'{}': animation 'move': ", decreasing.string())));

    const std::filesystem::path zero = gltf::write_gltf(
        "zero_rotation.gltf", animated_root({.path = "rotation", .times = {0, 1}, .values = {0, 0, 0, 0, 0, 0, 0, 1}}));
    CHECK(import_error(zero, anim::ErrorCode::InvalidData)
              .starts_with(std::format("'{}': animation 'move': ", zero.string())));
}
