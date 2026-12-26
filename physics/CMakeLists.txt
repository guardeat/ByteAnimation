# bytee::anim_physics — physical characters on BytePhysics' API (bytee::physics), independent of the engine behind it:
# ragdoll descriptions and PhysicalCharacter. A program links one BytePhysics implementation (bytee::physics_jolt, or
# bytee::physics_scripted for logic tests).
add_library(bytee_anim_physics STATIC
    src/physical_character.cpp
    src/ragdoll.cpp
    src/ragdoll_desc.cpp
    src/ragdoll_validation.cpp
)
add_library(bytee::anim_physics ALIAS bytee_anim_physics)
target_include_directories(bytee_anim_physics PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_anim_physics PUBLIC bytee::anim bytee::physics)
bytee_anim_configure_target(bytee_anim_physics)
