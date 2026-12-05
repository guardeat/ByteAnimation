add_executable(01_clip_player main.cpp clip_playback.cpp event_log.cpp look_at.cpp options.cpp orbit_camera.cpp
                              physics_mode.cpp player.cpp player_ui.cpp screenshot.cpp skeleton_lines.cpp)
target_link_libraries(01_clip_player PRIVATE bytee_anim_sample_common bytee_anim_sample_imgui bytee::anim_physics
                                             bytee::physics_jolt)
target_compile_definitions(01_clip_player PRIVATE "BYTEE_ANIM_SAMPLE_ASSETS=\"${BYTEE_ANIM_SAMPLE_ASSETS}\"")
bytee_anim_configure_target(01_clip_player)
