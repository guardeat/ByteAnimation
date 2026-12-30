# User-facing build options. See docs/architecture.md §13.

set(BYTEE_ANIM_ASSERTS "AUTO" CACHE STRING "BYTEE_ANIM_ASSERT: AUTO (unless NDEBUG), ON, OFF")
set_property(CACHE BYTEE_ANIM_ASSERTS PROPERTY STRINGS AUTO ON OFF)
if(NOT BYTEE_ANIM_ASSERTS MATCHES "^(AUTO|ON|OFF)$")
    message(FATAL_ERROR "BYTEE_ANIM_ASSERTS='${BYTEE_ANIM_ASSERTS}' is invalid. Valid values: AUTO, ON, OFF")
endif()

option(BYTEE_ANIM_WARNINGS_AS_ERRORS "Treat warnings as errors in ByteAnimation targets" ON)
option(BYTEE_ANIM_LTO "Link-time optimization for Release builds" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_ANIM_BUILD_IMPORTER "Build the glTF importer (bytee::anim_importer, fetches cgltf)" ON)
option(BYTEE_ANIM_BUILD_PHYSICS
    "Build the physics module (bytee::anim_physics: physical characters on BytePhysics)" ON)
option(BYTEE_ANIM_BUILD_PHYSICS_JOLT
    "Build the Jolt-backed tests, benchmarks and samples (BytePhysics' bytee::physics_jolt, fetches Jolt Physics)" ON)
# The samples compile shaders: without glslangValidator (Vulkan SDK) they are off by default, so that everything else
# builds on any machine. The same cache variable as ByteGPU's.
set(samples_default OFF)
if(PROJECT_IS_TOP_LEVEL)
    find_program(BYTEE_GLSLANG_VALIDATOR glslangValidator HINTS "$ENV{VULKAN_SDK}/bin" "$ENV{VULKAN_SDK}/Bin")
    if(BYTEE_GLSLANG_VALIDATOR)
        set(samples_default ON)
    else()
        message(STATUS "ByteAnimation: glslangValidator not found (Vulkan SDK), samples are off by default")
    endif()
endif()
option(BYTEE_ANIM_BUILD_SAMPLES "Build the ByteGPU samples (needs the importer, ByteGPU and Vulkan)"
    ${samples_default})
option(BYTEE_ANIM_DOWNLOAD_ASSETS
    "Download the Khronos glTF sample models (the model-based importer tests and the samples need them)" ON)
option(BYTEE_ANIM_BUILD_TESTS "Build ByteAnimation tests" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_ANIM_BUILD_BENCHMARKS "Build ByteAnimation micro-benchmarks" ${PROJECT_IS_TOP_LEVEL})

set(BYTEE_ANIM_SANITIZE "" CACHE STRING "Sanitizer for top-level builds: address (ASan+UBSan) or thread (TSan)")
set_property(CACHE BYTEE_ANIM_SANITIZE PROPERTY STRINGS "" address thread)
if(NOT BYTEE_ANIM_SANITIZE MATCHES "^(|address|thread)$")
    message(FATAL_ERROR "BYTEE_ANIM_SANITIZE='${BYTEE_ANIM_SANITIZE}' is invalid. Valid values: address, thread")
endif()

# Source directories of the ByteEngine libraries: the sibling directory when there is one; empty: the pinned version is
# fetched (bytee_anim_find_library).
function(bytee_anim_library_dir_option name library description)
    set(sibling "${PROJECT_SOURCE_DIR}/../${library}")
    if(NOT EXISTS "${sibling}/CMakeLists.txt")
        set(sibling "")
    endif()
    set(${name} "${sibling}" CACHE PATH "${library} source directory (${description}); empty: fetch the pinned version")
endfunction()

bytee_anim_library_dir_option(BYTEE_ANIM_BYTEMATH_DIR ByteMath "used unless a bytee::math target already exists")
bytee_anim_library_dir_option(BYTEE_ANIM_BYTEPHYSICS_DIR BytePhysics
    "used unless a bytee::physics target already exists")
bytee_anim_library_dir_option(BYTEE_ANIM_BYTEGPU_DIR ByteGPU "samples only")
bytee_anim_library_dir_option(BYTEE_ANIM_BYTERENDER_DIR ByteRender "samples only")
bytee_anim_library_dir_option(BYTEE_ANIM_BYTEPLATFORM_DIR BytePlatform "samples only")
