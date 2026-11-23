#include <bytee/anim/archive.hpp>

#include <array>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>

namespace bytee::anim {

static_assert(std::endian::native == std::endian::little, "the archive format assumes a little-endian host");
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "the archive format stores IEEE floats");

namespace {

// File layout (all little-endian):
//   magic (4 bytes), version (u32)
//   skeleton: joint count (u32), then per joint: name (u32 length + bytes), parent (u16), translation (3 f32),
//             rotation (4 f32), scale (3 f32)
//   clip:     name, duration (f32), skeleton fingerprint (u64), joint count (u32), then the four channels
//             (translation, rotation, scale, stiffness), each: key count (u32), offsets ((joints + 1) u32),
//             interpolation (joints u8), times (keys f32), values (keys x components f32);
//             version 2: contact count (u32), contacts (joint u16, start f32, end f32), marker count (u32), markers
//             (f32); version 3: event count (u32), events (name, time f32)
constexpr std::uint32_t k_skeleton_magic = 0x4B535942; // "BYSK"
constexpr std::uint32_t k_clip_magic = 0x4C435942;     // "BYCL"

class Writer {
private:
    std::vector<std::byte> bytes_;

public:
    template <class Value_>
        requires std::is_trivially_copyable_v<Value_>
    void put(const Value_& value) {
        const auto raw = std::bit_cast<std::array<std::byte, sizeof(Value_)>>(value);
        bytes_.insert(bytes_.end(), raw.begin(), raw.end());
    }

    template <class Value_>
        requires std::is_trivially_copyable_v<Value_>
    void put_array(std::span<const Value_> values) {
        const auto raw = std::as_bytes(values);
        bytes_.insert(bytes_.end(), raw.begin(), raw.end());
    }

    void put_string(std::string_view text) {
        put(static_cast<std::uint32_t>(text.size()));
        put_array(std::as_bytes(std::span{text.data(), text.size()}));
    }

    [[nodiscard]] std::vector<std::byte> finish() && { return std::move(bytes_); }
};

// Reads with bounds checks; after the first failure every read fails and returns zeros.
class Reader {
private:
    std::span<const std::byte> bytes_;
    std::size_t offset_ = 0;
    bool failed_ = false;

public:
    explicit Reader(std::span<const std::byte> bytes)
        : bytes_(bytes) {}

    [[nodiscard]] bool failed() const noexcept { return failed_; }
    [[nodiscard]] bool at_end() const noexcept { return offset_ == bytes_.size(); }

    template <class Value_>
        requires std::is_trivially_copyable_v<Value_>
    [[nodiscard]] Value_ get() {
        Value_ value{};
        if (!take(sizeof(Value_))) {
            return value;
        }
        std::memcpy(&value, bytes_.data() + offset_ - sizeof(Value_), sizeof(Value_));
        return value;
    }

    template <class Value_>
        requires std::is_trivially_copyable_v<Value_>
    [[nodiscard]] std::vector<Value_> get_array(std::size_t count) {
        // Check the size first: a corrupt count must not allocate gigabytes.
        if (failed_ || count > (bytes_.size() - offset_) / sizeof(Value_)) {
            failed_ = true;
            return {};
        }
        std::vector<Value_> values(count);
        std::memcpy(values.data(), bytes_.data() + offset_, count * sizeof(Value_));
        offset_ += count * sizeof(Value_);
        return values;
    }

    [[nodiscard]] std::string get_string() {
        const auto size = get<std::uint32_t>();
        const std::vector<char> chars = get_array<char>(size);
        return {chars.begin(), chars.end()};
    }

private:
    bool take(std::size_t size) {
        if (failed_ || size > bytes_.size() - offset_) {
            failed_ = true;
            return false;
        }
        offset_ += size;
        return true;
    }
};

[[nodiscard]] bool is_finite(float value) noexcept {
    return std::isfinite(value);
}
[[nodiscard]] bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
[[nodiscard]] bool is_finite(math::Quat q) noexcept {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

// Saved rotations are already unit length; renormalizing them again would change their last bits, so only clearly
// denormalized ones (hand-edited or damaged data) are fixed.
[[nodiscard]] math::Quat normalize_if_needed(math::Quat q) noexcept {
    return math::abs(math::length_squared(q) - 1.0f) > 1e-5f ? math::normalize(q) : q;
}

[[nodiscard]] std::unexpected<Error> corrupt(std::string_view what, std::string_view detail) {
    return make_error(ErrorCode::InvalidData, "corrupt {} data: {}", what, detail);
}

// The version, if the magic matches and the version is supported (1 .. k_archive_version).
[[nodiscard]] Result<std::uint32_t> read_header(Reader& reader, std::uint32_t magic, std::string_view what) {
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

} // namespace

namespace detail {

struct ClipAccess {
    template <class Value_>
    static void write_channel(Writer& writer, const Channel<Value_>& channel) {
        writer.put(static_cast<std::uint32_t>(channel.times.size()));
        writer.put_array(std::span<const std::uint32_t>{channel.offsets});
        writer.put_array(std::span<const Interpolation>{channel.interpolation});
        writer.put_array(std::span<const float>{channel.times});
        writer.put_array(std::span<const Value_>{channel.values});
    }

    // Validates everything sample() relies on: offsets, key counts, time order, finite values, ranges.
    template <class Value_>
    static Result<Channel<Value_>> read_channel(Reader& reader, std::size_t joint_count, float duration) {
        Channel<Value_> channel;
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
        for (std::size_t joint = 0; joint < joint_count; ++joint) {
            const std::uint32_t begin = channel.offsets[joint];
            const std::uint32_t end = channel.offsets[joint + 1];
            if (end <= begin || end > key_count) {
                return corrupt("clip", "a joint has no keys");
            }
            const auto mode = static_cast<std::uint8_t>(channel.interpolation[joint]);
            if (mode > static_cast<std::uint8_t>(Interpolation::Step)) {
                return corrupt("clip", "unknown interpolation");
            }
            for (std::uint32_t k = begin; k < end; ++k) {
                const float time = channel.times[k];
                if (!std::isfinite(time) || time < 0.0f || time > duration ||
                    (k > begin && time <= channel.times[k - 1])) {
                    return corrupt("clip", "invalid key times");
                }
                Value_& value = channel.values[k];
                if (!is_finite(value)) {
                    return corrupt("clip", "non-finite key value");
                }
                if constexpr (std::same_as<Value_, math::Quat>) {
                    if (math::length_squared(value) <= 0.0f) {
                        return corrupt("clip", "zero quaternion");
                    }
                    value = normalize_if_needed(value);
                }
                if constexpr (std::same_as<Value_, float>) {
                    if (value < 0.0f || value > 1.0f) {
                        return corrupt("clip", "stiffness outside [0, 1]");
                    }
                }
            }
        }
        return channel;
    }

    static std::vector<std::byte> save(const Clip& clip) {
        Writer writer;
        writer.put(k_clip_magic);
        writer.put(k_archive_version);
        writer.put_string(clip.name_);
        writer.put(clip.duration_);
        writer.put(clip.skeleton_fingerprint_);
        writer.put(static_cast<std::uint32_t>(clip.joint_count()));
        write_channel(writer, clip.translations_);
        write_channel(writer, clip.rotations_);
        write_channel(writer, clip.scales_);
        write_channel(writer, clip.stiffness_);
        writer.put(static_cast<std::uint32_t>(clip.contacts_.size()));
        for (const Contact& contact : clip.contacts_) {
            writer.put(contact.joint);
            writer.put(contact.start);
            writer.put(contact.end);
        }
        writer.put(static_cast<std::uint32_t>(clip.sync_markers_.size()));
        writer.put_array(std::span<const float>{clip.sync_markers_});
        writer.put(static_cast<std::uint32_t>(clip.events_.size()));
        for (const ClipEvent& event : clip.events_) {
            writer.put_string(event.name);
            writer.put(event.time);
        }
        return std::move(writer).finish();
    }

    static Result<Clip> load(std::span<const std::byte> bytes, const Skeleton& skeleton) {
        Reader reader{bytes};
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
        if (!std::isfinite(clip.duration_) || clip.duration_ < 0.0f) {
            return corrupt("clip", "invalid duration");
        }
        if (clip.skeleton_fingerprint_ != skeleton.fingerprint() || joint_count != skeleton.joint_count()) {
            return make_error(ErrorCode::InvalidData, "clip '{}' was saved for another skeleton", clip.name_);
        }
        Result<Channel<math::Vec3>> translations = read_channel<math::Vec3>(reader, joint_count, clip.duration_);
        if (!translations) {
            return std::unexpected{std::move(translations.error())};
        }
        Result<Channel<math::Quat>> rotations = read_channel<math::Quat>(reader, joint_count, clip.duration_);
        if (!rotations) {
            return std::unexpected{std::move(rotations.error())};
        }
        Result<Channel<math::Vec3>> scales = read_channel<math::Vec3>(reader, joint_count, clip.duration_);
        if (!scales) {
            return std::unexpected{std::move(scales.error())};
        }
        Result<Channel<float>> stiffness = read_channel<float>(reader, joint_count, clip.duration_);
        if (!stiffness) {
            return std::unexpected{std::move(stiffness.error())};
        }
        std::vector<Contact> contacts;
        std::vector<float> markers;
        if (*version >= 2) {
            const auto contact_count = reader.get<std::uint32_t>();
            // Each contact is 10 bytes: refuse counts the remaining bytes cannot hold before allocating.
            if (reader.failed() || contact_count > bytes.size() / 10) {
                return corrupt("clip", "truncated");
            }
            contacts.resize(contact_count);
            for (Contact& contact : contacts) {
                contact.joint = reader.get<JointIndex>();
                contact.start = reader.get<float>();
                contact.end = reader.get<float>();
            }
            const auto marker_count = reader.get<std::uint32_t>();
            markers = reader.get_array<float>(marker_count);
            if (reader.failed()) {
                return corrupt("clip", "truncated");
            }
        }
        std::vector<ClipEvent> events;
        if (*version >= 3) {
            const auto event_count = reader.get<std::uint32_t>();
            // Each event takes at least 8 bytes.
            if (reader.failed() || event_count > bytes.size() / 8) {
                return corrupt("clip", "truncated");
            }
            events.resize(event_count);
            for (ClipEvent& event : events) {
                event.name = reader.get_string();
                event.time = reader.get<float>();
            }
            if (reader.failed()) {
                return corrupt("clip", "truncated");
            }
        }
        if (!reader.at_end()) {
            return corrupt("clip", "trailing bytes");
        }
        clip.translations_ = *std::move(translations);
        clip.rotations_ = *std::move(rotations);
        clip.scales_ = *std::move(scales);
        clip.stiffness_ = *std::move(stiffness);
        // with_contacts validates them (joints, times, marker order) like any other source.
        Result<Clip> annotated = clip.with_contacts(std::move(contacts), std::move(markers));
        if (annotated) {
            annotated = annotated->with_events(std::move(events));
        }
        if (!annotated) {
            return corrupt("clip", annotated.error().message);
        }
        return annotated;
    }
};

} // namespace detail

std::vector<std::byte> save(const Skeleton& skeleton) {
    Writer writer;
    writer.put(k_skeleton_magic);
    writer.put(k_archive_version);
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
    Reader reader{bytes};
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
        if (!is_finite(desc.rest.translation) || !is_finite(desc.rest.rotation) || !is_finite(desc.rest.scale) ||
            math::length_squared(desc.rest.rotation) <= 0.0f) {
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
    return detail::ClipAccess::save(clip);
}

Result<Clip> load_clip(std::span<const std::byte> bytes, const Skeleton& skeleton) {
    return detail::ClipAccess::load(bytes, skeleton);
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
