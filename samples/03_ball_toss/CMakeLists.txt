add_executable(03_ball_toss main.cpp fox.cpp game.cpp hud.cpp physical_body.cpp playground.cpp thrower.cpp)
# The sample owns its Jolt world, as a game would: it links Jolt itself (privately) and hands it to anim::JoltBackend.
target_link_libraries(03_ball_toss PRIVATE bytee_anim_sample_common bytee_anim_sample_imgui bytee::anim_physics_jolt
                                           Jolt)
target_compile_definitions(03_ball_toss PRIVATE "BYTEE_ANIM_SAMPLE_ASSETS=\"${BYTEE_ANIM_SAMPLE_ASSETS}\"")
bytee_anim_configure_target(03_ball_toss)
