# bytee::anim_importer — glTF import (cgltf, linked privately).
bytee_anim_fetch_cgltf()

add_library(bytee_anim_importer STATIC
    src/gltf.cpp
    src/gltf_channels.cpp
)
add_library(bytee::anim_importer ALIAS bytee_anim_importer)
target_include_directories(bytee_anim_importer PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_anim_importer PUBLIC bytee::anim PRIVATE bytee_anim_cgltf)
bytee_anim_configure_target(bytee_anim_importer)
