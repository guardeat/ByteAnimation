# Dependencies. The core library depends only on ByteMath, the physics module on BytePhysics; third-party code is for
# tests and benchmarks, pinned by SHA-256.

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

# BytePhysics: the physics API (bytee::physics) and its implementations, from the sibling directory unless the parent
# project already provides them. Only what ByteAnimation uses is built: no BytePhysics tests or benchmarks; its Jolt
# implementation (which fetches Jolt) when the Jolt-backed tests, benchmarks or samples are built.
function(bytee_anim_add_bytephysics)
    if(TARGET bytee::physics)
        return()
    endif()
    if(NOT EXISTS "${BYTEE_ANIM_BYTEPHYSICS_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "BytePhysics not found in BYTEE_ANIM_BYTEPHYSICS_DIR='${BYTEE_ANIM_BYTEPHYSICS_DIR}'")
    endif()
    set(BYTEE_PHYSICS_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_BUILD_JOLT ${BYTEE_ANIM_BUILD_PHYSICS_JOLT} CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_LTO ${BYTEE_ANIM_LTO} CACHE BOOL "" FORCE)
    set(BYTEE_PHYSICS_ASSERTS ${BYTEE_ANIM_ASSERTS} CACHE STRING "" FORCE)
    add_subdirectory("${BYTEE_ANIM_BYTEPHYSICS_DIR}" "${PROJECT_BINARY_DIR}/_deps/bytephysics" EXCLUDE_FROM_ALL)
endfunction()
