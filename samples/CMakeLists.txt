# Samples. ByteGPU, ByteRender and BytePlatform are used here only: the libraries never depend on them.
#
# Everything seen is drawn by ByteRender. Windows, input and the frame clock are BytePlatform's. The pass that draws Dear ImGui is ByteGPU's own sample helper
# (samples/common) and what feeds it input is BytePlatform's (samples/imgui): both are compiled from those source trees
# rather than copied. The libraries themselves come from add_subdirectory.

bytee_anim_find_library(bytegpu_dir ByteGPU "${BYTEE_ANIM_BYTEGPU_DIR}"
    89e9877b7b23f9a87f1001922121637d97d1bb5b
    3ffd307dbff837e160cd9dd051d0bdc3f8f93aad88f33cdfabc65cb0d9c9d9a7)
if(NOT TARGET bytee::gpu_graph)
    add_subdirectory("${bytegpu_dir}" "${PROJECT_BINARY_DIR}/_deps/bytegpu" EXCLUDE_FROM_ALL)
endif()
set(bytegpu_common "${bytegpu_dir}/samples/common")
bytee_anim_find_library(byterender_dir ByteRender "${BYTEE_ANIM_BYTERENDER_DIR}"
    bff98ab4845ae3ede480d52d63b337d5494ad28b
    49ac6665b667021e439a44016f10d1dd9798a1a446ef243de39053f6b336e542)
if(NOT TARGET bytee::render)
    add_subdirectory("${byterender_dir}" "${PROJECT_BINARY_DIR}/_deps/byterender" EXCLUDE_FROM_ALL)
endif()

# GLSL -> SPIR-V embedded as C++ arrays, like ByteGPU's bytee_add_shaders (whose paths are relative to the calling
# project, so it cannot be called from here): `#include "imgui.vert.hpp"` -> shaders::imgui_vert.
function(bytee_anim_add_shaders target)
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES")
    if(NOT BYTEE_GLSLANG_VALIDATOR)
        message(FATAL_ERROR "glslangValidator not found (install the Vulkan SDK, or glslang via Homebrew on macOS; or "
                            "configure with -DBYTEE_ANIM_BUILD_SAMPLES=OFF)")
    endif()
    set(output_dir "${CMAKE_CURRENT_BINARY_DIR}/${target}_shaders")
    foreach(source IN LISTS arg_SOURCES)
        get_filename_component(source_path "${source}" ABSOLUTE)
        get_filename_component(file_name "${source}" NAME)
        string(MAKE_C_IDENTIFIER "${file_name}" variable_name)
        set(spirv "${output_dir}/${file_name}.spv")
        set(header "${output_dir}/${file_name}.hpp")
        set(depfile "${output_dir}/${file_name}.d")
        add_custom_command(
            OUTPUT "${header}"
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${output_dir}"
            COMMAND "${BYTEE_GLSLANG_VALIDATOR}" -V --target-env vulkan1.3 --quiet $<$<CONFIG:Debug>:-g>
                    "-I${bytegpu_dir}/shaders" # ByteGPU's shader headers (bytee/bindless.glsl)
                    --depfile "${depfile}" -o "${spirv}" "${source_path}"
            COMMAND "${CMAKE_COMMAND}" -DINPUT=${spirv} -DOUTPUT=${header} -DNAME=${variable_name} -DNAMESPACE=shaders
                    -P "${bytegpu_dir}/cmake/bytee_embed_spirv.cmake"
            DEPENDS "${source_path}"
            DEPFILE "${depfile}"
            COMMENT "Compiling shader ${file_name}"
            VERBATIM
            COMMAND_EXPAND_LISTS
        )
        target_sources(${target} PRIVATE "${header}")
    endforeach()
    target_include_directories(${target} PRIVATE "${output_dir}")
endfunction()

# BytePlatform on GLFW, and Dear ImGui fed from its events (bytee_platform_sample_imgui).
bytee_anim_find_library(byteplatform_dir BytePlatform "${BYTEE_ANIM_BYTEPLATFORM_DIR}"
    43c3a6053c83573679786725712263750e001b89
    4a6527e5e81c6e2bf22fc638e2461040c3941f6c78d0ae2d43a9399f38e6dae8)
if(NOT TARGET bytee::platform)
    add_subdirectory("${byteplatform_dir}" "${PROJECT_BINARY_DIR}/_deps/byteplatform" EXCLUDE_FROM_ALL)
endif()
if(NOT TARGET bytee_platform_sample_imgui)
    add_subdirectory("${byteplatform_dir}/samples/imgui" "${PROJECT_BINARY_DIR}/_deps/byteplatform_imgui"
        EXCLUDE_FROM_ALL)
endif()

add_library(bytee_anim_sample_imgui STATIC "${bytegpu_common}/imgui_pass.cpp")
target_include_directories(bytee_anim_sample_imgui PUBLIC "${bytegpu_common}")
target_link_libraries(bytee_anim_sample_imgui PUBLIC bytee::gpu_graph bytee_platform_sample_imgui)
bytee_anim_add_shaders(bytee_anim_sample_imgui SOURCES "${bytegpu_common}/shaders/imgui.vert"
                                                    "${bytegpu_common}/shaders/imgui.frag")
bytee_anim_configure_target(bytee_anim_sample_imgui)

# Shared by the samples (headers under <bytee/samples/...>): the windowed app and its frame loop, GPU setup, ImGui,
# character models (glTF meshes), model facts, skinning, the ground and sky, and offscreen screenshots.
add_library(bytee_anim_sample_common STATIC common/src/app.cpp common/src/backdrop.cpp common/src/character_model.cpp common/src/command_line.cpp
                                            common/src/executable_path.cpp common/src/gpu.cpp
                                            common/src/model_info.cpp common/src/offscreen.cpp
                                            common/src/player_input.cpp common/src/species.cpp)
target_include_directories(bytee_anim_sample_common PUBLIC common/include
                                                    PRIVATE "${byteplatform_dir}/samples/bytegpu")
target_link_libraries(bytee_anim_sample_common PUBLIC bytee::platform_glfw bytee_anim_sample_imgui bytee::render
                                                      bytee::anim_importer bytee::anim_physics PRIVATE bytee_anim_cgltf)
bytee_anim_configure_target(bytee_anim_sample_common)

# Sample models: the Khronos glTF sample models the tests use.
bytee_anim_download_test_assets(sample_assets_dir)

# BYTEE_ANIM_SAMPLE_ASSETS: the models' directory relative to the executable (samples::beside_executable), so the
# samples run from any working directory and the build directory can be moved.
function(bytee_anim_use_sample_assets target)
    target_compile_definitions(${target} PRIVATE
        "BYTEE_ANIM_SAMPLE_ASSETS=\"$<PATH:RELATIVE_PATH,${sample_assets_dir},$<TARGET_FILE_DIR:${target}>>\"")
endfunction()

add_subdirectory(01_clip_player)
add_subdirectory(02_fox_hunt)
add_subdirectory(03_ball_toss)
