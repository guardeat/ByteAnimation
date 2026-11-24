# bytee::anim_physics — physical characters, independent of any physics engine: ragdoll descriptions, the
# PhysicsBackend interface and PhysicalCharacter. Engines plug in behind the interface (bytee::anim_physics_jolt).
add_library(bytee_anim_physics STATIC
    src/physical_character.cpp
    src/ragdoll.cpp
    src/ragdoll_desc.cpp
    src/ragdoll_validation.cpp
)
add_library(bytee::anim_physics ALIAS bytee_anim_physics)
target_include_directories(bytee_anim_physics PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_anim_physics PUBLIC bytee::anim)
bytee_anim_configure_target(bytee_anim_physics)
