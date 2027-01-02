# Dependencies. The core library depends only on ByteMath, the physics module on BytePhysics; third-party code is for
# tests and benchmarks, pinned by SHA-256.

# Populate directly instead of through a sub-build, whose own cache records absolute paths: after the project directory
# is moved, `cmake --fresh` is then enough (CMake 3.30+; older versions need the build directory deleted).
if(POLICY CMP0168)
    cmake_policy(SET CMP0168 NEW)
endif()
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
    # doctest only declares std::ostream by default, which MSVC's standard library does not get along with.
    target_compile_definitions(bytee_anim_doctest INTERFACE DOCTEST_CONFIG_USE_STD_HEADERS)
endfunction()

# Sets <out_dir> to the source directory of a ByteEngine library: `dir` (its BYTEE_ANIM_<LIBRARY>_DIR option), or, when
# that is empty, the given commit fetched from GitHub. The caller adds it (SOURCE_SUBDIR do-not-build) because
# FetchContent_Declare knows EXCLUDE_FROM_ALL only since CMake 3.28.
function(bytee_anim_find_library out_dir library dir commit sha256)
    if(NOT dir)
        string(TOLOWER "${library}" name)
        FetchContent_Declare(${name}
            URL https://github.com/guardeat/${library}/archive/${commit}.tar.gz
            URL_HASH SHA256=${sha256}
            SOURCE_SUBDIR do-not-build
        )
        FetchContent_MakeAvailable(${name})
        set(dir "${${name}_SOURCE_DIR}")
    elseif(NOT EXISTS "${dir}/CMakeLists.txt")
        message(FATAL_ERROR "${library} not found in '${dir}'")
    endif()
    set(${out_dir} "${dir}" PARENT_SCOPE)
endfunction()

# ByteMath: header-only, unless the parent project already provides bytee::math.
function(bytee_anim_add_bytemath)
    if(TARGET bytee::math)
        return()
    endif()
    bytee_anim_find_library(source_dir ByteMath "${BYTEE_ANIM_BYTEMATH_DIR}"
        de6e7adc2965602e0004c0394780cc24c3261f73
        4b4c453f8ee7a922d1e7fa0a2c0aea7454c31ad9b5ee08e987f0f2fdd854eeca)
    add_subdirectory("${source_dir}" "${PROJECT_BINARY_DIR}/_deps/bytemath" EXCLUDE_FROM_ALL)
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

# Downloads `url` to `path` unless a file with that SHA-256 is already there. A failed attempt is repeated after a pause
# (servers refuse requests for a moment when many arrive). Sets <out_error> to the last failure, empty on success.
function(bytee_anim_download url path sha256 out_error)
    set(${out_error} "" PARENT_SCOPE)
    if(EXISTS "${path}")
        file(SHA256 "${path}" actual)
        if(actual STREQUAL sha256)
            return()
        endif()
    endif()
    foreach(pause IN ITEMS 0 5 15 30)
        execute_process(COMMAND "${CMAKE_COMMAND}" -E sleep ${pause})
        file(DOWNLOAD "${url}" "${path}" TLS_VERIFY ON STATUS status)
        list(GET status 0 status_code)
        if(status_code EQUAL 0)
            file(SHA256 "${path}" actual)
            if(actual STREQUAL sha256)
                return()
            endif()
            set(status "SHA-256 is ${actual}, not ${sha256}")
        endif()
    endforeach()
    file(REMOVE "${path}")
    set(${out_error} "${status}" PARENT_SCOPE)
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
        bytee_anim_download("${assets_url}/${model}/glTF-Binary/${model}.glb" "${assets_dir}/${model}.glb"
            ${sha256} error)
        if(error)
            message(FATAL_ERROR "downloading test model ${model} failed: ${error}. Offline, configure with "
                                "-DBYTEE_ANIM_DOWNLOAD_ASSETS=OFF (and -DBYTEE_ANIM_BUILD_SAMPLES=OFF): the tests that "
                                "need the models are left out.")
        endif()
    endforeach()
    set(${out_dir} "${assets_dir}" PARENT_SCOPE)
endfunction()

# BytePhysics: the physics API (bytee::physics) and its implementations, unless the parent project already provides
# them. Only what ByteAnimation uses is built: no BytePhysics tests or benchmarks; its Jolt implementation (which
# fetches Jolt) when the Jolt-backed tests, benchmarks or samples are built.
function(bytee_anim_add_bytephysics)
    if(TARGET bytee::physics)
        return()
    endif()
    bytee_anim_find_library(source_dir BytePhysics "${BYTEE_ANIM_BYTEPHYSICS_DIR}"
        7abbc558b92b82b268c606f97f6a061a065257d1
        6db6e513bd22133aefced32efb70e16a3de2aa44afbd0c903972de7cd147bc9a)
    set(BYTEE_PHYSICS_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_BUILD_JOLT ${BYTEE_ANIM_BUILD_PHYSICS_JOLT} CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_LTO ${BYTEE_ANIM_LTO} CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_ASSERTS ${BYTEE_ANIM_ASSERTS} CACHE STRING "" FORCE)
    add_subdirectory("${source_dir}" "${PROJECT_BINARY_DIR}/_deps/bytephysics" EXCLUDE_FROM_ALL)
endfunction()
