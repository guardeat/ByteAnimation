add_executable(01_clip_player main.cpp character.cpp character_pass.cpp)
target_link_libraries(01_clip_player PRIVATE bytee_anim_sample_imgui bytee_anim_sample_window bytee::anim_importer
                                             bytee_anim_cgltf)
target_compile_definitions(01_clip_player PRIVATE "BYTEE_ANIM_SAMPLE_ASSETS=\"${BYTEE_ANIM_SAMPLE_ASSETS}\"")
bytee_anim_add_shaders(01_clip_player SOURCES shaders/skinned.vert shaders/skinned.frag shaders/ground.vert
                                              shaders/ground.frag shaders/lines.vert shaders/lines.frag)
bytee_anim_configure_target(01_clip_player)
