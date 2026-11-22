#pragma once

// Build switches and BYTEE_ANIM_ASSERT.
//
// Asserts are on unless NDEBUG is defined (Debug builds), or forced with BYTEE_ANIM_ENABLE_ASSERTS /
// BYTEE_ANIM_DISABLE_ASSERTS (CMake: BYTEE_ANIM_ASSERTS = AUTO / ON / OFF). Every translation unit of a program must
// use the same setting.

#include <cstdio>
#include <cstdlib>
#include <format>
#include <source_location>
#include <string>
#include <string_view>
#include <utility>

#if defined(BYTEE_ANIM_ENABLE_ASSERTS) && defined(BYTEE_ANIM_DISABLE_ASSERTS)
    #error "BYTEE_ANIM_ENABLE_ASSERTS and BYTEE_ANIM_DISABLE_ASSERTS are both defined"
#endif
#if !defined(BYTEE_ANIM_ENABLE_ASSERTS) && !defined(BYTEE_ANIM_DISABLE_ASSERTS) && !defined(NDEBUG)
    #define BYTEE_ANIM_ENABLE_ASSERTS
#endif

namespace bytee::anim::detail {

// Prints the failed condition, message and location to stderr, then aborts.
[[noreturn]] inline void assert_failed(std::string_view expression, std::string_view message,
                                       const std::source_location& location) noexcept {
    const std::string text =
        std::format("[bytee::anim][assert] {}:{}: in '{}'\n  condition: {}\n  message:   {}\n", location.file_name(),
                    location.line(), location.function_name(), expression, message);
    std::fputs(text.c_str(), stderr);
    std::fflush(stderr);
#if defined(_MSC_VER)
    // The report above says everything: no CRT message box or error-reporting dialog (they block unattended runs).
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
    std::abort();
}

template <class... Args_>
[[noreturn]] void assert_failed(std::string_view expression, const std::source_location& location,
                                std::format_string<Args_...> format, Args_&&... args) noexcept {
    assert_failed(expression, std::format(format, std::forward<Args_>(args)...), location);
}

// Never defined: only named inside sizeof() so disabled asserts still "use" their operands (no unused warnings)
// without evaluating them.
template <class... Args_>
bool assert_operands(Args_&&... args) noexcept;

} // namespace bytee::anim::detail

// BYTEE_ANIM_ASSERT(condition, "message")
// BYTEE_ANIM_ASSERT(condition, "row {} out of range [0, {})", row, size)
//
// For programmer errors only. When disabled, neither the condition nor the message arguments are evaluated.
#if defined(BYTEE_ANIM_ENABLE_ASSERTS)
    #define BYTEE_ANIM_ASSERT(condition, ...)                                                                          \
        do {                                                                                                           \
            if (!(condition)) [[unlikely]] {                                                                           \
                ::bytee::anim::detail::assert_failed(#condition, std::source_location::current(), __VA_ARGS__);        \
            }                                                                                                          \
        } while (false)
#else
    #define BYTEE_ANIM_ASSERT(condition, ...)                                                                          \
        do {                                                                                                           \
            static_cast<void>(sizeof(::bytee::anim::detail::assert_operands((condition), __VA_ARGS__)));               \
        } while (false)
#endif
