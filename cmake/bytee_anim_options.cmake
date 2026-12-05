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
    "Build the physics module (bytee::anim_physics: physical characters on BytePhysics, from the sibling directory)" ON)
option(BYTEE_ANIM_BUILD_PHYSICS_JOLT
    "Build the Jolt-backed tests, benchmarks and samples (BytePhysics' bytee::physics_jolt, fetches Jolt Physics)" ON)
option(BYTEE_ANIM_BUILD_SAMPLES "Build the ByteRender samples (needs the importer, ByteRender and Vulkan)"
    ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_ANIM_DOWNLOAD_ASSETS
    "Download the Khronos glTF sample models (the model-based importer tests and the samples need them)" ON)
option(BYTEE_ANIM_BUILD_TESTS "Build ByteAnimation tests" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_ANIM_BUILD_BENCHMARKS "Build ByteAnimation micro-benchmarks" ${PROJECT_IS_TOP_LEVEL})

set(BYTEE_ANIM_SANITIZE "" CACHE STRING "Sanitizer for top-level builds: address (ASan+UBSan) or thread (TSan)")
set_property(CACHE BYTEE_ANIM_SANITIZE PROPERTY STRINGS "" address thread)
if(NOT BYTEE_ANIM_SANITIZE MATCHES "^(|address|thread)$")
    message(FATAL_ERROR "BYTEE_ANIM_SANITIZE='${BYTEE_ANIM_SANITIZE}' is invalid. Valid values: address, thread")
endif()

set(BYTEE_ANIM_BYTEMATH_DIR "${PROJECT_SOURCE_DIR}/../ByteMath" CACHE PATH
    "ByteMath source directory (used unless a bytee::math target already exists)")
set(BYTEE_ANIM_BYTEPHYSICS_DIR "${PROJECT_SOURCE_DIR}/../BytePhysics" CACHE PATH
    "BytePhysics source directory (used unless a bytee::physics target already exists)")
set(BYTEE_ANIM_BYTERENDER_DIR "${PROJECT_SOURCE_DIR}/../ByteRender" CACHE PATH
    "ByteRender source directory (samples only)")
