#pragma once

// Private: little-endian binary writing and bounds-checked reading for the runtime format (archive.cpp).

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace bytee::anim::detail {

// Values are written as their in-memory bytes: the format is defined for little-endian hosts with IEEE floats.
static_assert(std::endian::native == std::endian::little, "the archive format assumes a little-endian host");
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "the archive format stores IEEE floats");

template <class Value_>
concept Binary = std::is_trivially_copyable_v<Value_>;

class BinaryWriter {
private:
    std::vector<std::byte> bytes_;

public:
    template <Binary Value_>
    void put(const Value_& value) {
        const auto raw = std::bit_cast<std::array<std::byte, sizeof(Value_)>>(value);
        bytes_.insert(bytes_.end(), raw.begin(), raw.end());
    }

    template <Binary Value_>
    void put_array(std::span<const Value_> values) {
        const std::span<const std::byte> raw = std::as_bytes(values);
        bytes_.insert(bytes_.end(), raw.begin(), raw.end());
    }

    // A u32 count, then the elements.
    template <Binary Value_>
    void put_counted(std::span<const Value_> values) {
        put(static_cast<std::uint32_t>(values.size()));
        put_array(values);
    }

    // A u32 length, then the characters (no terminator).
    void put_string(std::string_view text) { put_counted(std::span{text.data(), text.size()}); }

    [[nodiscard]] std::vector<std::byte> finish() && { return std::move(bytes_); }
};

// Reads with bounds checks: after the first failure every read fails and returns zeros / empty values, so a caller
// may read a whole section and check failed() once.
class BinaryReader {
private:
    std::span<const std::byte> bytes_;
    std::size_t offset_ = 0;
    bool failed_ = false;

public:
    explicit BinaryReader(std::span<const std::byte> bytes)
        : bytes_(bytes) {}

    [[nodiscard]] bool failed() const noexcept { return failed_; }
    [[nodiscard]] bool at_end() const noexcept { return offset_ == bytes_.size(); }

    // False, and failed from now on, unless the unread bytes can hold `count` records of `record_size` bytes. Counts
    // come from the data: checking them before allocating keeps a corrupt count from allocating gigabytes.
    [[nodiscard]] bool can_hold(std::size_t count, std::size_t record_size) noexcept {
        if (failed_ || count > (bytes_.size() - offset_) / record_size) {
            failed_ = true;
        }
        return !failed_;
    }

    template <Binary Value_>
    [[nodiscard]] Value_ get() {
        Value_ value{};
        if (can_hold(1, sizeof(Value_))) {
            std::memcpy(&value, bytes_.data() + offset_, sizeof(Value_));
            offset_ += sizeof(Value_);
        }
        return value;
    }

    template <Binary Value_>
    [[nodiscard]] std::vector<Value_> get_array(std::size_t count) {
        if (!can_hold(count, sizeof(Value_))) {
            return {};
        }
        std::vector<Value_> values(count);
        if (count > 0) { // an empty vector's data() may be null, which memcpy does not accept
            std::memcpy(values.data(), bytes_.data() + offset_, count * sizeof(Value_));
            offset_ += count * sizeof(Value_);
        }
        return values;
    }

    // A u32 count, then the elements.
    template <Binary Value_>
    [[nodiscard]] std::vector<Value_> get_counted() {
        const auto count = get<std::uint32_t>();
        return get_array<Value_>(count);
    }

    [[nodiscard]] std::string get_string() {
        const auto size = get<std::uint32_t>();
        if (!can_hold(size, 1)) {
            return {};
        }
        std::string text(reinterpret_cast<const char*>(bytes_.data() + offset_), size);
        offset_ += size;
        return text;
    }
};

} // namespace bytee::anim::detail
