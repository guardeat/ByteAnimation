bytee_anim_fetch_doctest()

add_executable(bytee_anim_tests
    main.cpp
    test_archive.cpp
    test_character.cpp
    test_clip.cpp
    test_contacts.cpp
    test_config.cpp
    test_config_disabled.cpp
    test_error.cpp
    test_goals.cpp
    test_ik.cpp
    test_inertializer.cpp
    test_motion.cpp
    test_pose.cpp
    test_skeleton.cpp
    test_sync.cpp
)
target_include_directories(bytee_anim_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(bytee_anim_tests PRIVATE bytee_anim_doctest)
bytee_anim_configure_target(bytee_anim_tests)
add_test(NAME bytee_anim_tests COMMAND bytee_anim_tests)

# Importer tests on the Khronos glTF sample models (see bytee_anim_download_test_assets).
if(BYTEE_ANIM_BUILD_IMPORTER)
    bytee_anim_download_test_assets(assets_dir)
    target_sources(bytee_anim_tests PRIVATE test_gltf.cpp)
    # The importer brings bytee::anim; linking both directly would list the core library twice (a linker warning).
    target_link_libraries(bytee_anim_tests PRIVATE bytee::anim_importer)
    target_compile_definitions(bytee_anim_tests PRIVATE "BYTEE_ANIM_TEST_ASSETS=\"${assets_dir}\"")
else()
    target_link_libraries(bytee_anim_tests PRIVATE bytee::anim)
endif()

# Physics tests (Jolt): ragdolls, joint limits, motors and reactions.
if(BYTEE_ANIM_BUILD_PHYSICS)
    target_sources(bytee_anim_tests PRIVATE test_ragdoll.cpp test_ragdoll_motors.cpp test_reactions.cpp)
    target_link_libraries(bytee_anim_tests PRIVATE bytee::anim_physics)
endif()

# Death tests: the program must abort with the expected report.
function(bytee_anim_add_death_test name source expected)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE bytee::anim)
    bytee_anim_configure_target(${name})
    add_test(NAME ${name}
        COMMAND "${CMAKE_COMMAND}" "-DEXECUTABLE=$<TARGET_FILE:${name}>" "-DEXPECTED=${expected}"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/death/expect_abort.cmake"
    )
endfunction()

# The assert macro itself (header-only: asserts forced on in this program).
bytee_anim_add_death_test(bytee_anim_assert_failure death/assert_failure.cpp
    "tests[/\\\\]death[/\\\\]assert_failure.cpp:8: in '[^']*main[^']*'.*condition: joint < count.*message:   joint 7 out of range [[]0, 4[)]")
target_compile_definitions(bytee_anim_assert_failure PRIVATE BYTEE_ANIM_ENABLE_ASSERTS)

# Asserts inside the compiled library fire only when the library is built with asserts on.
if(BYTEE_ANIM_ASSERTS STREQUAL "ON" OR (BYTEE_ANIM_ASSERTS STREQUAL "AUTO" AND CMAKE_BUILD_TYPE STREQUAL "Debug"))
    set(BYTEE_ANIM_LIBRARY_ASSERTS ON)
else()
    set(BYTEE_ANIM_LIBRARY_ASSERTS OFF)
endif()

if(BYTEE_ANIM_LIBRARY_ASSERTS)
    bytee_anim_add_death_test(bytee_anim_pose_size_mismatch death/pose_size_mismatch.cpp
        "condition: pose.joint_count[(][)] == count.*message:   pose has 1 joints, skeleton 2")
    bytee_anim_add_death_test(bytee_anim_joint_out_of_range death/joint_out_of_range.cpp
        "message:   joint 1 out of range [[]0, 1[)]")
    bytee_anim_add_death_test(bytee_anim_clip_pose_mismatch death/clip_pose_mismatch.cpp
        "message:   pose has 1 joints, clip 'walk' 2")
    bytee_anim_add_death_test(bytee_anim_motion_other_builder death/motion_other_builder.cpp
        "message:   blend: motions of another builder")
endif()
