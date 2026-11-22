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

# cgltf: single-header glTF 2.0 loader for the importer. Its implementation is a separate target built without
# ByteAnimation's warning flags (third-party code), included as a system header.
function(bytee_anim_fetch_cgltf)
    if(TARGET bytee_anim_cgltf)
        return()
    endif()
    FetchContent_Declare(cgltf
        URL https://github.com/jkuhlmann/cgltf/archive/refs/tags/v1.15.tar.gz
        URL_HASH SHA256=84e352092e5cd6aab7f66de62ddb66beb5e6f18d412ca9d12950d7a55bfef25a
        SOURCE_SUBDIR do-not-build
    )
    FetchContent_MakeAvailable(cgltf)
    add_library(bytee_anim_cgltf STATIC "${PROJECT_SOURCE_DIR}/importer/src/cgltf_implementation.cpp")
    target_include_directories(bytee_anim_cgltf SYSTEM PUBLIC "${cgltf_SOURCE_DIR}")
    set_target_properties(bytee_anim_cgltf PROPERTIES CXX_EXTENSIONS OFF)
    target_compile_features(bytee_anim_cgltf PRIVATE cxx_std_23)
endfunction()
