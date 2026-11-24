# bytee::anim_physics — physics-driven animation with Jolt Physics (linked privately: no Jolt types in its headers).
bytee_anim_fetch_jolt()

add_library(bytee_anim_physics STATIC
    src/jolt_runtime.cpp
    src/physics_world.cpp
    src/ragdoll.cpp
    src/ragdoll_build.cpp
    src/ragdoll_desc.cpp
    src/ragdoll_validation.cpp
    src/reactions.cpp
)
add_library(bytee::anim_physics ALIAS bytee_anim_physics)
target_include_directories(bytee_anim_physics PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_anim_physics PUBLIC bytee::anim PRIVATE Jolt)
bytee_anim_configure_target(bytee_anim_physics)
