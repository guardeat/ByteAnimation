#include <bytee/samples/executable_path.hpp>

#include <system_error>

#if defined(__APPLE__)
    #include <cstdint>
    #include <mach-o/dyld.h>
    #include <string>
#elif defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #include <string>
    #include <windows.h>
#endif

namespace bytee::samples {

namespace {

// The running executable; empty when the system does not say.
std::filesystem::path executable_path() {
#if defined(__APPLE__)
    std::uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size); // reports the size needed, including the terminator
    std::string path(size, '\0');
    if (_NSGetExecutablePath(path.data(), &size) != 0) {
        return {};
    }
    return path.c_str();
#elif defined(_WIN32)
    std::wstring path(32768, L'\0'); // the longest path Windows supports
    path.resize(GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size())));
    return path;
#else
    std::error_code error;
    return std::filesystem::read_symlink("/proc/self/exe", error);
#endif
}

} // namespace

std::filesystem::path beside_executable(const std::filesystem::path& relative) {
    std::error_code error;
    const std::filesystem::path executable = std::filesystem::canonical(executable_path(), error);
    return error ? relative : (executable.parent_path() / relative).lexically_normal();
}

} // namespace bytee::samples
