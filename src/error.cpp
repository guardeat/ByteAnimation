#include <bytee/anim/error.hpp>

namespace bytee::anim {

std::string_view to_string(ErrorCode code) noexcept {
    switch (code) {
    case ErrorCode::InvalidArgument: return "invalid argument";
    case ErrorCode::InvalidData: return "invalid data";
    case ErrorCode::Io: return "i/o error";
    case ErrorCode::CapacityExceeded: return "capacity exceeded";
    }
    return "unknown error";
}

} // namespace bytee::anim
