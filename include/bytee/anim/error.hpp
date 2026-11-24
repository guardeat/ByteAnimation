#pragma once

// Errors for fallible operations (bad data, invalid descriptions). Programmer errors assert instead (config.hpp).
//
//   Result<Skeleton> SkeletonBuilder::build() const {
//       if (duplicate) return make_error(ErrorCode::InvalidData, "duplicate joint name '{}'", name);
//       return skeleton;
//   }

#include <expected>
#include <format>
#include <string>
#include <string_view>
#include <utility>

namespace bytee::anim {

enum class ErrorCode {
    InvalidArgument,  // a parameter outside its documented range
    InvalidData,      // input data (descriptions, files) is inconsistent
    Io,               // a file could not be read or written
    CapacityExceeded, // a fixed capacity is used up (e.g. a physics world's bodies)
};

[[nodiscard]] std::string_view to_string(ErrorCode code) noexcept;

struct Error {
    ErrorCode code = ErrorCode::InvalidArgument;
    std::string message;
};

template <class Value_>
using Result = std::expected<Value_, Error>;

// Creates an error with a formatted message: `return make_error(ErrorCode::InvalidData, "joint '{}'", name);`
template <class... Args_>
[[nodiscard]] std::unexpected<Error> make_error(ErrorCode code, std::format_string<Args_...> format, Args_&&... args) {
    return std::unexpected<Error>{Error{code, std::format(format, std::forward<Args_>(args)...)}};
}

} // namespace bytee::anim
