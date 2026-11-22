# Dependencies. The core library depends only on ByteMath; third-party code is for tests and benchmarks, pinned by
# SHA-256.

include(FetchContent)

# doctest: header-only test framework; its own CMake is not used.
function(bytee_anim_fetch_doctest)
    if(TARGET bytee_anim_doctest)
        return()
    endif()
    FetchContent_Declare(doctest
        URL https://github.com/doctest/doctest/archive/refs/tags/v2.4.12.tar.gz
        URL_HASH SHA256=73381c7aa4dee704bd935609668cf41880ea7f19fa0504a200e13b74999c2d70
        SOURCE_SUBDIR do-not-build
    )
    FetchContent_MakeAvailable(doctest)
    add_library(bytee_anim_doctest INTERFACE)
    target_include_directories(bytee_anim_doctest SYSTEM INTERFACE "${doctest_SOURCE_DIR}")
endfunction()

# ByteMath: header-only, from the sibling directory unless the parent project already provides bytee::math.
function(bytee_anim_add_bytemath)
    if(TARGET bytee::math)
        return()
    endif()
    if(NOT EXISTS "${BYTEE_ANIM_BYTEMATH_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "ByteMath not found in BYTEE_ANIM_BYTEMATH_DIR='${BYTEE_ANIM_BYTEMATH_DIR}'")
    endif()
    add_subdirectory("${BYTEE_ANIM_BYTEMATH_DIR}" "${PROJECT_BINARY_DIR}/_deps/bytemath" EXCLUDE_FROM_ALL)
endfunction()
