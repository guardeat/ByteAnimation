# ByteRender samples. ByteRender is used here only: the libraries never depend on it.
#
# The window and Dear ImGui helpers are ByteRender's own sample helpers (samples/common), compiled from the ByteRender
# source tree rather than copied; ByteRender's engine libraries come from add_subdirectory.

if(NOT EXISTS "${BYTEE_ANIM_BYTERENDER_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "ByteRender not found in BYTEE_ANIM_BYTERENDER_DIR='${BYTEE_ANIM_BYTERENDER_DIR}' "
                        "(or configure with -DBYTEE_ANIM_BUILD_SAMPLES=OFF)")
endif()
if(NOT TARGET bytee::render_graph)
    add_subdirectory("${BYTEE_ANIM_BYTERENDER_DIR}" "${PROJECT_BINARY_DIR}/_deps/byterender" EXCLUDE_FROM_ALL)
endif()
set(byterender_common "${BYTEE_ANIM_BYTERENDER_DIR}/samples/common")

# GLSL -> SPIR-V embedded as C++ arrays, like ByteRender's bytee_add_shaders (whose paths are relative to the calling
# project, so it cannot be called from here): `#include "skinned.vert.hpp"` -> shaders::skinned_vert.
function(bytee_anim_add_shaders target)
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES")
    if(NOT BYTEE_GLSLANG_VALIDATOR)
        message(FATAL_ERROR "glslangValidator not found (install the Vulkan SDK, or glslang via Homebrew on macOS)")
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
                    "-I${BYTEE_ANIM_BYTERENDER_DIR}/shaders" # ByteRender's shader headers (bytee/bindless.glsl)
                    --depfile "${depfile}" -o "${spirv}" "${source_path}"
            COMMAND "${CMAKE_COMMAND}" -DINPUT=${spirv} -DOUTPUT=${header} -DNAME=${variable_name} -DNAMESPACE=shaders
                    -P "${BYTEE_ANIM_BYTERENDER_DIR}/cmake/bytee_embed_spirv.cmake"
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

# Window (GLFW) and Dear ImGui helpers.
bytee_fetch_glfw()
bytee_fetch_imgui()
if(APPLE)
    set(native_window_source "${byterender_common}/native_window_macos.mm")
elseif(WIN32)
    set(native_window_source "${byterender_common}/native_window_win32.cpp")
else()
    set(native_window_source "${byterender_common}/native_window_linux.cpp")
endif()
add_library(bytee_anim_sample_window STATIC "${byterender_common}/sample_window.cpp" "${native_window_source}")
target_include_directories(bytee_anim_sample_window PUBLIC "${byterender_common}")
target_link_libraries(bytee_anim_sample_window PUBLIC bytee::rhi PRIVATE glfw)
if(APPLE)
    target_link_libraries(bytee_anim_sample_window PRIVATE "-framework QuartzCore" "-framework AppKit")
endif()
bytee_anim_configure_target(bytee_anim_sample_window)

add_library(bytee_anim_sample_imgui STATIC "${byterender_common}/imgui_pass.cpp")
target_include_directories(bytee_anim_sample_imgui PUBLIC "${byterender_common}")
target_link_libraries(bytee_anim_sample_imgui PUBLIC bytee::render_graph bytee_imgui)
bytee_anim_add_shaders(bytee_anim_sample_imgui SOURCES "${byterender_common}/shaders/imgui.vert"
                                                       "${byterender_common}/shaders/imgui.frag")
bytee_anim_configure_target(bytee_anim_sample_imgui)

# Shared by the samples (headers under <bytee/samples/...>): the windowed app and its frame loop, GPU setup, ImGui,
# character models (glTF meshes), model facts, skinning, the scene renderer and offscreen screenshots.
add_library(bytee_anim_sample_common STATIC common/src/app.cpp common/src/character_model.cpp common/src/command_line.cpp common/src/gpu.cpp
                                            common/src/model_info.cpp common/src/offscreen.cpp
                                            common/src/player_input.cpp common/src/scene_pass.cpp common/src/species.cpp)
target_include_directories(bytee_anim_sample_common PUBLIC common/include)
target_link_libraries(bytee_anim_sample_common PUBLIC bytee_anim_sample_window bytee_anim_sample_imgui bytee::render_graph bytee_imgui
                                                      bytee::anim_importer bytee::anim_physics PRIVATE bytee_anim_cgltf)
bytee_anim_add_shaders(bytee_anim_sample_common SOURCES common/shaders/skinned.vert common/shaders/skinned.frag
                                                        common/shaders/ground.vert common/shaders/ground.frag
                                                        common/shaders/lines.vert common/shaders/lines.frag)
bytee_anim_configure_target(bytee_anim_sample_common)

# Sample models: the Khronos glTF sample models the tests use.
bytee_anim_download_test_assets(BYTEE_ANIM_SAMPLE_ASSETS)

add_subdirectory(01_clip_player)
add_subdirectory(02_fox_hunt)
add_subdirectory(03_ball_toss)
