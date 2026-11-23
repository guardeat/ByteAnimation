#pragma once

// The runtime file format: skeletons and clips as compact binary blobs that load without any importer.
//
//   const std::vector<std::byte> bytes = anim::save(skeleton);
//   anim::Result<anim::Skeleton> loaded = anim::load_skeleton(bytes);
//   anim::Result<anim::Clip> walk = anim::load_clip(clip_bytes, *loaded);   // checks the skeleton fingerprint
//
// Little-endian, versioned, and validated on load as untrusted input: a corrupt or mismatched blob is an
// ErrorCode::InvalidData error, never undefined behavior.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/skeleton.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <vector>

namespace bytee::anim {

// Version 2 adds clip contacts and sync markers, version 3 clip events; older clips still load (without them).
inline constexpr std::uint32_t k_archive_version = 3;

[[nodiscard]] std::vector<std::byte> save(const Skeleton& skeleton);
[[nodiscard]] std::vector<std::byte> save(const Clip& clip);

[[nodiscard]] Result<Skeleton> load_skeleton(std::span<const std::byte> bytes);
// The clip must have been saved for `skeleton` (same Skeleton::fingerprint()).
[[nodiscard]] Result<Clip> load_clip(std::span<const std::byte> bytes, const Skeleton& skeleton);

// Whole-file helpers (ErrorCode::Io on failure).
[[nodiscard]] Result<std::vector<std::byte>> read_file(const std::filesystem::path& path);
[[nodiscard]] Result<void> write_file(const std::filesystem::path& path, std::span<const std::byte> bytes);

} // namespace bytee::anim
