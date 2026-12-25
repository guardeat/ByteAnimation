#pragma once

// Files shipped next to the program, found wherever it was started from or moved to.

#include <filesystem>

namespace bytee::samples {

// `relative` resolved against the directory of the running executable (against the working directory, should the
// system not say where the executable is).
[[nodiscard]] std::filesystem::path beside_executable(const std::filesystem::path& relative);

} // namespace bytee::samples
