add_executable(01_clip_player main.cpp clip_playback.cpp event_log.cpp look_at.cpp options.cpp orbit_camera.cpp
                              physics_mode.cpp player.cpp player_ui.cpp screenshot.cpp skeleton_lines.cpp)
target_link_libraries(01_clip_player PRIVATE bytee_anim_sample_common bytee_anim_sample_imgui bytee::anim_physics
                                             bytee::physics_jolt)
bytee_anim_use_sample_assets(01_clip_player)
bytee_anim_configure_target(01_clip_player)
