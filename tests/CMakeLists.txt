bytee_anim_fetch_doctest()
find_package(Threads REQUIRED)

# One test executable per module, each linking only what it tests; one ctest entry per test file (doctest's source
# file filter), so ctest reports and runs them separately.
function(bytee_anim_add_test_executable name)
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES;LIBRARIES")
    add_executable(${name} main.cpp ${arg_SOURCES})
    target_include_directories(${name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(${name} PRIVATE bytee_anim_doctest ${arg_LIBRARIES})
    target_compile_definitions(${name} PRIVATE "BYTEE_ANIM_TEST_OUTPUT_DIR=\"${CMAKE_CURRENT_BINARY_DIR}\"")
    bytee_anim_configure_target(${name})
    foreach(source IN LISTS arg_SOURCES)
        get_filename_component(stem "${source}" NAME_WE)
        add_test(NAME ${name}.${stem} COMMAND ${name} "--source-file=*${source}")
        # A filter that selects nothing would pass silently.
        set_tests_properties(${name}.${stem} PROPERTIES FAIL_REGULAR_EXPRESSION "test cases: +0 [|]")
    endforeach()
endfunction()

bytee_anim_add_test_executable(bytee_anim_core_tests
    SOURCES
        test_archive.cpp
        test_character.cpp
        test_clip.cpp
        test_config.cpp
        test_config_disabled.cpp
        test_contacts.cpp
        test_error.cpp
        test_goals.cpp
        test_ik.cpp
        test_inertializer.cpp
        test_motion.cpp
        test_pose.cpp
        test_skeleton.cpp
        test_sync.cpp
        test_threads.cpp
    LIBRARIES bytee::anim Threads::Threads
)

# Importer tests on the Khronos glTF sample models (see bytee_anim_download_test_assets).
if(BYTEE_ANIM_BUILD_IMPORTER)
    bytee_anim_download_test_assets(assets_dir)
    bytee_anim_add_test_executable(bytee_anim_importer_tests
        SOURCES test_gltf.cpp test_gltf_errors.cpp test_gltf_files.cpp
        LIBRARIES bytee::anim_importer
    )
    target_compile_definitions(bytee_anim_importer_tests PRIVATE "BYTEE_ANIM_TEST_ASSETS=\"${assets_dir}\"")
endif()

# Physics tests (Jolt): ragdolls, joint limits, motors and reactions.
if(BYTEE_ANIM_BUILD_PHYSICS)
    bytee_anim_add_test_executable(bytee_anim_physics_tests
        SOURCES test_physics_world.cpp test_ragdoll.cpp test_ragdoll_motors.cpp test_ragdoll_shapes.cpp
            test_reaction_states.cpp test_reactions.cpp
        LIBRARIES bytee::anim_physics
    )
endif()

# Allocation tests: frames allocate nothing. Their executables replace the global operator new with a counting one
# (allocation/counting_allocator.cpp, not a test file: added outside the per-file ctest entries), so the replacement
# never affects the other tests.
bytee_anim_add_test_executable(bytee_anim_allocation_tests
    SOURCES allocation/test_allocations.cpp
    LIBRARIES bytee::anim
)
target_sources(bytee_anim_allocation_tests PRIVATE allocation/counting_allocator.cpp)
if(BYTEE_ANIM_BUILD_PHYSICS)
    bytee_anim_add_test_executable(bytee_anim_physics_allocation_tests
        SOURCES allocation/test_physics_allocations.cpp
        LIBRARIES bytee::anim_physics
    )
    target_sources(bytee_anim_physics_allocation_tests PRIVATE allocation/counting_allocator.cpp)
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
