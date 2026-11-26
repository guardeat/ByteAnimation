# bytee::anim_physics_jolt — Jolt Physics behind the PhysicsBackend interface (Jolt linked privately: no Jolt types in
# its headers): JoltWorld, a world of its own, and JoltBackend, a game's own Jolt system.
bytee_anim_fetch_jolt()

add_library(bytee_anim_physics_jolt STATIC
    src/jolt_backend.cpp
    src/jolt_ragdoll_build.cpp
    src/jolt_ragdolls.cpp
    src/jolt_runtime.cpp
    src/jolt_world.cpp
)
add_library(bytee::anim_physics_jolt ALIAS bytee_anim_physics_jolt)
target_include_directories(bytee_anim_physics_jolt PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_anim_physics_jolt PUBLIC bytee::anim_physics PRIVATE Jolt)
bytee_anim_configure_target(bytee_anim_physics_jolt)
