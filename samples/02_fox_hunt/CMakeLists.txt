add_executable(02_fox_hunt main.cpp fox.cpp game.cpp hud.cpp hunter.cpp)
target_link_libraries(02_fox_hunt PRIVATE bytee_anim_sample_common bytee_anim_sample_imgui bytee::anim_physics
                                          bytee::physics_jolt)
target_compile_definitions(02_fox_hunt PRIVATE "BYTEE_ANIM_SAMPLE_ASSETS=\"${BYTEE_ANIM_SAMPLE_ASSETS}\"")
bytee_anim_configure_target(02_fox_hunt)
