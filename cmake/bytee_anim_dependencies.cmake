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

# Khronos glTF sample models for tests and samples, downloaded into the build tree (never committed) from
# KhronosGroup/glTF-Sample-Assets at a pinned commit, verified by SHA-256; a matching file is not downloaded again.
# Licenses: docs/architecture.md §13. Sets <out_dir> to the directory holding <Model>.glb.
function(bytee_anim_download_test_assets out_dir)
    set(assets_dir "${PROJECT_BINARY_DIR}/test_assets")
    set(assets_url "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/e124e8d8d7330a5372bc2b4d00d39a4a9d7997ea/Models")
    foreach(asset IN ITEMS
            "CesiumMan:b7001eaeea8254bd44773bcd247e78696d94169388fbb2a1800fc69434e777d9"
            "Fox:d97044e701822bac5a62696459b27d7b375aada5de8574ed4362edbba94771f7"
            "RiggedFigure:d6be85417d3e256861ee733eea6916093a7af7c79c16366181fd8abcaeb38cf5"
            "RiggedSimple:3a79dabb67bb0cd598a18d08b954d9d357c27c30672f82ef5d3f4e7fe6ca3401")
        string(REPLACE ":" ";" parts "${asset}")
        list(GET parts 0 model)
        list(GET parts 1 sha256)
        file(DOWNLOAD "${assets_url}/${model}/glTF-Binary/${model}.glb" "${assets_dir}/${model}.glb"
            EXPECTED_HASH SHA256=${sha256} TLS_VERIFY ON STATUS status)
        list(GET status 0 status_code)
        if(NOT status_code EQUAL 0)
            message(FATAL_ERROR "downloading test model ${model} failed: ${status}. Offline, configure with "
                                "-DBYTEE_ANIM_DOWNLOAD_ASSETS=OFF (and -DBYTEE_ANIM_BUILD_SAMPLES=OFF): the tests that "
                                "need the models are left out.")
        endif()
    endforeach()
    set(${out_dir} "${assets_dir}" PARENT_SCOPE)
endfunction()

# Jolt Physics for the physics module (bytee::anim_physics links it privately). Built with its own CMake: no tools,
# tests, GPU compute, debug renderer or profiler; floating-point exception traps off (they would fire in other code
# running during a physics step); its own warning flags off (third-party code); its headers are SYSTEM includes for
# our targets. Single precision.
function(bytee_anim_fetch_jolt)
    if(TARGET Jolt)
        return()
    endif()
    foreach(option IN ITEMS ENABLE_ALL_WARNINGS OVERRIDE_CXX_FLAGS INTERPROCEDURAL_OPTIMIZATION
                            FLOATING_POINT_EXCEPTIONS_ENABLED DEBUG_RENDERER_IN_DEBUG_AND_RELEASE
                            PROFILER_IN_DEBUG_AND_RELEASE ENABLE_OBJECT_STREAM ENABLE_INSTALL GENERATE_DEBUG_SYMBOLS
                            JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_CPU_COMPUTE
                            TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER)
        set(${option} OFF CACHE BOOL "" FORCE)
    endforeach()
    # The features turned off above leave some of Jolt's source files empty; macOS ranlib warns about each empty
    # object file ("has no symbols"). Provably harmless, so silenced for Jolt only (this function's scope).
    # Apple's ar builds the symbol table itself (warning too), so it skips it (S) and the quiet ranlib builds it.
    if(APPLE)
        set(CMAKE_CXX_ARCHIVE_CREATE "<CMAKE_AR> Sqc <TARGET> <LINK_FLAGS> <OBJECTS>")
        set(CMAKE_CXX_ARCHIVE_APPEND "<CMAKE_AR> Sq <TARGET> <LINK_FLAGS> <OBJECTS>")
        set(CMAKE_CXX_ARCHIVE_FINISH "<CMAKE_RANLIB> -no_warning_for_no_symbols -c <TARGET>")
    endif()
    # Jolt is optimized in Debug too (below): MSVC refuses /O2 with the runtime checks, so they are dropped for Jolt only
    # (this function's scope).
    string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
    FetchContent_Declare(jolt
        URL https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v5.6.0.tar.gz
        URL_HASH SHA256=6e069ee0172478cc78182047aac87e5310ba14a67a53348ae14cc37801fd3f8e
        SOURCE_SUBDIR Build
        SYSTEM
    )
    FetchContent_MakeAvailable(jolt)
    # Unoptimized, Jolt dominates every debug physics test and sample frame; optimizing it keeps Debug builds usable
    # while our own code stays unoptimized and debuggable. Sanitizer flags still apply (they are not optimization
    # flags), and Jolt's asserts still follow the build type.
    if(MSVC)
        target_compile_options(Jolt PRIVATE /W0 "$<$<CONFIG:Debug>:/O2;/Ob2>")
    else()
        target_compile_options(Jolt PRIVATE -w $<$<CONFIG:Debug>:-O2>)
    endif()
endfunction()
