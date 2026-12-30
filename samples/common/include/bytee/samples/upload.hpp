#pragma once

#include <bytee/anim/error.hpp>
#include <bytee/core/result.hpp>

#include <string_view>
#include <utility>

namespace bytee::samples {

// What render::Assets answered, as ByteAnimation's result; `what` names the thing in the message.
template <class Id_>
[[nodiscard]] anim::Result<Id_> uploaded(core::Result<Id_> added, std::string_view what) {
    if (!added) {
        return anim::make_error(anim::ErrorCode::InvalidData, "cannot upload {}: {}", what, added.error().message());
    }
    return *std::move(added);
}

} // namespace bytee::samples
