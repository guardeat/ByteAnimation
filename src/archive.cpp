#include "binary_io.hpp"
#include "validation.hpp"

#include <bytee/anim/archive.hpp>

#include <concepts>
#include <fstream>
#include <string>
#include <utility>

namespace bytee::anim {

namespace {

using detail::BinaryReader;
using detail::BinaryWriter;

// File layout (all little-endian):
//   magic (4 bytes), version (u32)
//   skeleton: joint count (u32), then per joint: name (u32 length + bytes), parent (u16, 0xFFFF for roots),
//             translation (3 f32), rotation (4 f32), scale (3 f32)
//   clip:     name, duration (f32), skeleton fingerprint (u64), joint count (u32), then the four channels
//             (translation, rotation, scale, stiffness), each: key count (u32), offsets ((joints + 1) u32),
//             interpolation (joints u8), times (keys f32), values (keys x components f32);
//             version 2: contact count (u32), contacts (joint u16, start f32, end f32), marker count (u32), markers
//             (f32); version 3: event count (u32), events (name, time f32)
constexpr std::uint32_t k_skeleton_magic = 0x4B535942; // "BYSK"
constexpr std::uint32_t k_clip_magic = 0x4C435942;     // "BYCL"
constexpr std::uint32_t k_annotations_version = 2;     // the first version with contacts and sync markers
constexpr std::uint32_t k_events_version = 3;          // the first version with events
constexpr std::size_t k_contact_size = sizeof(JointIndex) + 2 * sizeof(float);
constexpr std::size_t k_min_event_size = sizeof(std::uint32_t) + sizeof(float); // an empty name and a time

[[nodiscard]] std::unexpected<Error> corrupt(std::string_view what, std::string_view detail) {
    return make_error(ErrorCode::InvalidData, "corrupt {} data: {}", what, detail);
}

// Saved rotations are already unit length; renormalizing them again would change their last bits, so only clearly
// denormalized ones (hand-edited or damaged data) are fixed.
[[nodiscard]] math::Quat normalize_if_needed(math::Quat q) noexcept {
    return math::abs(math::length_squared(q) - 1.0f) > 1e-5f ? math::normalize(q) : q;
}

void write_header(BinaryWriter& writer, std::uint32_t magic) {
    writer.put(magic);
    writer.put(k_archive_version);
}

// The version, if the magic matches and the version is supported (1 .. k_archive_version).
[[nodiscard]] Result<std::uint32_t> read_header(BinaryReader& reader, std::uint32_t magic, std::string_view what) {
    const auto found_magic = reader.get<std::uint32_t>();
    const auto version = reader.get<std::uint32_t>();
    if (reader.failed() || found_magic != magic) {
        return make_error(ErrorCode::InvalidData, "not {} data", what);
    }
    if (version == 0 || version > k_archive_version) {
        return make_error(ErrorCode::InvalidData, "{} data has version {}, expected 1 to {}", what, version,
                          k_archive_version);
    }
    return version;
}

template <class Value_>
void write_channel(BinaryWriter& writer, const detail::Channel<Value_>& channel) {
    writer.put(static_cast<std::uint32_t>(channel.times.size()));
    writer.put_array(std::span{channel.offsets});
    writer.put_array(std::span{channel.interpolation});
    writer.put_array(std::span{channel.times});
    writer.put_array(std::span{channel.values});
}

// Reads one channel and validates everything sample() relies on: the offsets give every joint at least one key, and
// each joint's track passes the same checks as ClipBuilder's.
template <class Value_>
[[nodiscard]] Result<void> read_channel(BinaryReader& reader, const Skeleton& skeleton, std::string_view name,
                                        float duration, detail::Channel<Value_>& channel) {
    const std::size_t joint_count = skeleton.joint_count();
    const auto key_count = reader.get<std::uint32_t>();
    channel.offsets = reader.get_array<std::uint32_t>(joint_count + 1);
    channel.interpolation = reader.get_array<Interpolation>(joint_count);
    channel.times = reader.get_array<float>(key_count);
    channel.values = reader.get_array<Value_>(key_count);
    if (reader.failed()) {
        return corrupt("clip", "truncated");
    }
    if (channel.offsets.front() != 0 || channel.offsets.back() != key_count) {
        return corrupt("clip", "key offsets do not cover the keys");
    }
    for (JointIndex joint = 0; joint < joint_count; ++joint) {
        const std::uint32_t begin = channel.offsets[joint];
        const std::uint32_t end = channel.offsets[joint + 1];
        if (end < begin || end > key_count) {
            return corrupt("clip", "key offsets are out of order");
        }
        if (static_cast<std::uint8_t>(channel.interpolation[joint]) > static_cast<std::uint8_t>(Interpolation::Step)) {
            return corrupt("clip", "unknown interpolation");
        }
        const Result<void> valid = detail::validate_track<Value_>(
            name, skeleton.name(joint), end - begin,
            [&](std::size_t k) { return Key<Value_>{channel.times[begin + k], channel.values[begin + k]}; }, duration);
        if (!valid) {
            return corrupt("clip", valid.error().message);
        }
    }
    if constexpr (std::same_as<Value_, math::Quat>) {
        for (math::Quat& rotation : channel.values) {
            rotation = normalize_if_needed(rotation);
        }
    }
    return {};
}

void write_annotations(BinaryWriter& writer, const ClipAnnotations& annotations) {
    writer.put(static_cast<std::uint32_t>(annotations.contacts.size()));
    for (const Contact& contact : annotations.contacts) {
        writer.put(contact.joint);
        writer.put(contact.start);
        writer.put(contact.end);
    }
    writer.put_counted(std::span{annotations.sync_markers});
    writer.put(static_cast<std::uint32_t>(annotations.events.size()));
    for (const ClipEvent& event : annotations.events) {
        writer.put_string(event.name);
        writer.put(event.time);
    }
}

// Reads the annotations sections `version` has (none before version 2); Clip validates them.
[[nodiscard]] Result<ClipAnnotations> read_annotations(BinaryReader& reader, std::uint32_t version) {
    ClipAnnotations annotations;
    if (version >= k_annotations_version) {
        const auto contact_count = reader.get<std::uint32_t>();
        if (reader.can_hold(contact_count, k_contact_size)) {
            annotations.contacts.resize(contact_count);
            for (Contact& contact : annotations.contacts) {
                contact.joint = reader.get<JointIndex>();
                contact.start = reader.get<float>();
                contact.end = reader.get<float>();
            }
        }
        annotations.sync_markers = reader.get_counted<float>();
    }
    if (version >= k_events_version) {
        const auto event_count = reader.get<std::uint32_t>();
        if (reader.can_hold(event_count, k_min_event_size)) {
            annotations.events.resize(event_count);
            for (ClipEvent& event : annotations.events) {
                event.name = reader.get_string();
                event.time = reader.get<float>();
            }
        }
    }
    if (reader.failed()) {
        return corrupt("clip", "truncated");
    }
    return annotations;
}

} // namespace

std::vector<std::byte> save(const Skeleton& skeleton) {
    BinaryWriter writer;
    write_header(writer, k_skeleton_magic);
    writer.put(static_cast<std::uint32_t>(skeleton.joint_count()));
    for (JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const math::Transform& rest = skeleton.rest_pose()[joint];
        writer.put_string(skeleton.name(joint));
        writer.put(skeleton.parent(joint));
        writer.put(rest.translation);
        writer.put(rest.rotation);
        writer.put(rest.scale);
    }
    return std::move(writer).finish();
}

Result<Skeleton> load_skeleton(std::span<const std::byte> bytes) {
    BinaryReader reader{bytes};
    if (const Result<std::uint32_t> version = read_header(reader, k_skeleton_magic, "skeleton"); !version) {
        return std::unexpected{version.error()};
    }
    const auto joint_count = reader.get<std::uint32_t>();
    if (reader.failed() || joint_count > k_max_joints) {
        return corrupt("skeleton", "invalid joint count");
    }
    // Rebuilt through SkeletonBuilder: it validates names and the hierarchy, and the saved order (parents first,
    // depth-first) is exactly the order it produces again.
    std::vector<std::string> names;
    SkeletonBuilder builder;
    for (std::uint32_t joint = 0; joint < joint_count; ++joint) {
        JointDesc desc;
        desc.name = reader.get_string();
        const auto parent = reader.get<JointIndex>();
        desc.rest.translation = reader.get<math::Vec3>();
        desc.rest.rotation = reader.get<math::Quat>();
        desc.rest.scale = reader.get<math::Vec3>();
        if (reader.failed()) {
            return corrupt("skeleton", "truncated");
        }
        if (parent != k_no_parent && parent >= joint) {
            return corrupt("skeleton", "a parent does not come before its child");
        }
        if (!detail::is_valid_rest(desc.rest)) {
            return corrupt("skeleton", "invalid rest transform");
        }
        desc.rest.rotation = normalize_if_needed(desc.rest.rotation);
        if (parent != k_no_parent) {
            desc.parent = names[parent];
        }
        names.push_back(desc.name);
        builder.add(std::move(desc));
    }
    if (!reader.at_end()) {
        return corrupt("skeleton", "trailing bytes");
    }
    return builder.build();
}

std::vector<std::byte> save(const Clip& clip) {
    BinaryWriter writer;
    write_header(writer, k_clip_magic);
    writer.put_string(clip.name_);
    writer.put(clip.duration_);
    writer.put(clip.skeleton_fingerprint_);
    writer.put(static_cast<std::uint32_t>(clip.joint_count()));
    write_channel(writer, clip.channels_.translations);
    write_channel(writer, clip.channels_.rotations);
    write_channel(writer, clip.channels_.scales);
    write_channel(writer, clip.channels_.stiffness);
    write_annotations(writer, clip.annotations_);
    return std::move(writer).finish();
}

Result<Clip> load_clip(std::span<const std::byte> bytes, const Skeleton& skeleton) {
    BinaryReader reader{bytes};
    const Result<std::uint32_t> version = read_header(reader, k_clip_magic, "clip");
    if (!version) {
        return std::unexpected{version.error()};
    }
    Clip clip;
    clip.name_ = reader.get_string();
    clip.duration_ = reader.get<float>();
    clip.skeleton_fingerprint_ = reader.get<std::uint64_t>();
    const auto joint_count = reader.get<std::uint32_t>();
    if (reader.failed()) {
        return corrupt("clip", "truncated");
    }
    if (!detail::is_valid_duration(clip.duration_)) {
        return corrupt("clip", "invalid duration");
    }
    if (clip.skeleton_fingerprint_ != skeleton.fingerprint() || joint_count != skeleton.joint_count()) {
        return make_error(ErrorCode::InvalidData, "clip '{}' was saved for another skeleton", clip.name_);
    }
    const Result<void> channels = detail::for_each_channel(
        [&](std::string_view name, auto& channel) {
            return read_channel(reader, skeleton, name, clip.duration_, channel);
        },
        clip.channels_);
    if (!channels) {
        return std::unexpected{channels.error()};
    }
    Result<ClipAnnotations> annotations = read_annotations(reader, *version);
    if (!annotations) {
        return std::unexpected{std::move(annotations.error())};
    }
    if (!reader.at_end()) {
        return corrupt("clip", "trailing bytes");
    }
    if (const Result<void> valid = clip.set_annotations(*std::move(annotations)); !valid) {
        return corrupt("clip", valid.error().message);
    }
    return clip;
}

Result<std::vector<std::byte>> read_file(const std::filesystem::path& path) {
    std::ifstream file{path, std::ios::binary | std::ios::ate};
    if (!file) {
        return make_error(ErrorCode::Io, "cannot open '{}'", path.string());
    }
    const std::streamoff size = file.tellg();
    if (size < 0) {
        return make_error(ErrorCode::Io, "cannot read '{}'", path.string());
    }
    std::vector<std::byte> bytes(static_cast<std::size_t>(size));
    file.seekg(0);
    if (!file.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
        return make_error(ErrorCode::Io, "cannot read '{}'", path.string());
    }
    return bytes;
}

Result<void> write_file(const std::filesystem::path& path, std::span<const std::byte> bytes) {
    std::ofstream file{path, std::ios::binary | std::ios::trunc};
    if (!file || !file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
        return make_error(ErrorCode::Io, "cannot write '{}'", path.string());
    }
    return {};
}

} // namespace bytee::anim
