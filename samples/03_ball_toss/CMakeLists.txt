add_executable(03_ball_toss main.cpp fox.cpp game.cpp hud.cpp mover.cpp physical_body.cpp playground.cpp thrower.cpp)
# The sample owns its physics world, as a game would: BytePhysics on Jolt; no Jolt type in the sample's code.
target_link_libraries(03_ball_toss PRIVATE bytee_anim_sample_common bytee_anim_sample_imgui bytee::anim_physics
                                           bytee::physics_jolt)
bytee_anim_use_sample_assets(03_ball_toss)
bytee_anim_configure_target(03_ball_toss)
