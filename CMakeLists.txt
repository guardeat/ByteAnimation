cmake_minimum_required(VERSION 3.25)

# std::format needs macOS 13.3+ (libc++ availability). Must be set before project().
if(NOT DEFINED CMAKE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "13.3" CACHE STRING "Minimum macOS version")
endif()

project(ByteAnimation
    VERSION 0.1.0
    DESCRIPTION "Character animation with physics-driven poses (ByteEngine)"
    LANGUAGES CXX
)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(bytee_anim_options)

# Objective-C++ for the macOS sample window helper (attaches a CAMetalLayer); languages must be enabled at top level.
if(APPLE AND BYTEE_ANIM_BUILD_SAMPLES)
    enable_language(OBJCXX)
endif()
include(bytee_anim_compiler)
include(bytee_anim_dependencies)

if(PROJECT_IS_TOP_LEVEL)
    if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
    endif()
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
    bytee_anim_enable_sanitizers()
    bytee_anim_add_format_targets()
endif()

bytee_anim_add_bytemath()

# bytee::anim — the core library.
add_library(bytee_anim STATIC
    src/archive.cpp
    src/blend_space_weights.cpp
    src/character.cpp
    src/clip.cpp
    src/clip_annotations.cpp
    src/clip_builder.cpp
    src/clip_clocks.cpp
    src/compiler.cpp
    src/contacts.cpp
    src/error.cpp
    src/goals.cpp
    src/ik.cpp
    src/inertializer.cpp
    src/motion.cpp
    src/pose.cpp
    src/program.cpp
    src/program_lanes.cpp
    src/skeleton.cpp
    src/validation.cpp
)
add_library(bytee::anim ALIAS bytee_anim)
target_include_directories(bytee_anim PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(bytee_anim PUBLIC cxx_std_23)
target_link_libraries(bytee_anim PUBLIC bytee::math)
bytee_anim_configure_target(bytee_anim)
if(BYTEE_ANIM_ASSERTS STREQUAL "ON")
    target_compile_definitions(bytee_anim PUBLIC BYTEE_ANIM_ENABLE_ASSERTS)
elseif(BYTEE_ANIM_ASSERTS STREQUAL "OFF")
    target_compile_definitions(bytee_anim PUBLIC BYTEE_ANIM_DISABLE_ASSERTS)
endif()

if(BYTEE_ANIM_BUILD_IMPORTER)
    add_subdirectory(importer)
endif()

if(BYTEE_ANIM_BUILD_PHYSICS)
    add_subdirectory(physics)
    if(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
        add_subdirectory(physics_jolt)
    endif()
elseif(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
    message(FATAL_ERROR "BYTEE_ANIM_BUILD_PHYSICS_JOLT needs BYTEE_ANIM_BUILD_PHYSICS")
endif()

if(BYTEE_ANIM_BUILD_SAMPLES)
    if(NOT BYTEE_ANIM_BUILD_IMPORTER OR NOT BYTEE_ANIM_BUILD_PHYSICS_JOLT OR NOT BYTEE_ANIM_DOWNLOAD_ASSETS)
        message(FATAL_ERROR "BYTEE_ANIM_BUILD_SAMPLES needs BYTEE_ANIM_BUILD_IMPORTER, BYTEE_ANIM_BUILD_PHYSICS_JOLT and "
                            "BYTEE_ANIM_DOWNLOAD_ASSETS")
    endif()
    add_subdirectory(samples)
endif()

if(BYTEE_ANIM_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(BYTEE_ANIM_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
