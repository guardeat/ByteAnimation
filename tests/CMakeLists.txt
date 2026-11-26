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
        test_archive_formats.cpp
        test_blend_space_properties.cpp
        test_character.cpp
        test_character_state.cpp
        test_clip.cpp
        test_clip_annotations.cpp
        test_config.cpp
        test_config_disabled.cpp
        test_contacts.cpp
        test_error.cpp
        test_goals.cpp
        test_ik.cpp
        test_inertializer.cpp
        test_inertializer_properties.cpp
        test_motion.cpp
        test_pose.cpp
        test_pose_properties.cpp
        test_program.cpp
        test_skeleton.cpp
        test_sync.cpp
        test_threads.cpp
    LIBRARIES bytee::anim Threads::Threads
)
# Golden archive files (test_archive_formats.cpp).
target_compile_definitions(bytee_anim_core_tests
    PRIVATE "BYTEE_ANIM_TEST_DATA_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/data\""
)

# Importer tests: small inline files always; the Khronos glTF sample models (see bytee_anim_download_test_assets)
# when they are downloaded.
if(BYTEE_ANIM_BUILD_IMPORTER)
    set(importer_test_sources test_gltf_errors.cpp test_gltf_files.cpp)
    if(BYTEE_ANIM_DOWNLOAD_ASSETS)
        list(APPEND importer_test_sources test_gltf.cpp)
    endif()
    bytee_anim_add_test_executable(bytee_anim_importer_tests
        SOURCES ${importer_test_sources}
        LIBRARIES bytee::anim_importer
    )
    if(BYTEE_ANIM_DOWNLOAD_ASSETS)
        bytee_anim_download_test_assets(assets_dir)
        target_compile_definitions(bytee_anim_importer_tests PRIVATE "BYTEE_ANIM_TEST_ASSETS=\"${assets_dir}\"")
    endif()
endif()

# Physics logic tests: PhysicalCharacter on a scripted fake backend (support/fake_backend.hpp), no physics engine —
# exact and deterministic, and proof that a backend other than Jolt plugs in.
if(BYTEE_ANIM_BUILD_PHYSICS)
    bytee_anim_add_test_executable(bytee_anim_physics_logic_tests
        SOURCES test_physical_character.cpp test_physical_character_falls.cpp
        LIBRARIES bytee::anim_physics
    )
endif()

# Physics tests (Jolt): ragdolls, joint limits, motors and reactions.
if(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
    bytee_anim_add_test_executable(bytee_anim_physics_tests
        SOURCES test_physics_world.cpp test_ragdoll.cpp test_ragdoll_motors.cpp test_ragdoll_shapes.cpp
            test_reaction_states.cpp test_reactions.cpp
        LIBRARIES bytee::anim_physics_jolt
    )
endif()

# JoltBackend in a game's own Jolt system: the test plays the game (it initializes Jolt, owns and steps the system), so
# it links Jolt itself — privately, to this test only; the library still never exposes it. The PhysicsBackend contract
# is checked here for both Jolt backends (JoltWorld and JoltBackend).
if(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
    bytee_anim_add_test_executable(bytee_anim_physics_jolt_backend_tests
        SOURCES test_jolt_backend.cpp test_physics_backends.cpp
        LIBRARIES bytee::anim_physics_jolt Jolt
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
if(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
    bytee_anim_add_test_executable(bytee_anim_physics_allocation_tests
        SOURCES allocation/test_physics_allocations.cpp
        LIBRARIES bytee::anim_physics_jolt
    )
    target_sources(bytee_anim_physics_allocation_tests PRIVATE allocation/counting_allocator.cpp)
endif()

# Death tests: one program runs the case named by its argument, which must abort with the expected report. One ctest
# entry per case.
add_executable(bytee_anim_death_tests death/main.cpp death/assert_failure.cpp death/pose_cases.cpp
    death/motion_cases.cpp death/character_cases.cpp)
target_link_libraries(bytee_anim_death_tests PRIVATE bytee::anim)
bytee_anim_configure_target(bytee_anim_death_tests)

function(bytee_anim_add_death_case name expected)
    add_test(NAME bytee_anim_death_tests.${name}
        COMMAND "${CMAKE_COMMAND}" "-DEXECUTABLE=$<TARGET_FILE:bytee_anim_death_tests>" "-DCASE=${name}"
                "-DEXPECTED=${expected}" -P "${CMAKE_CURRENT_SOURCE_DIR}/death/expect_abort.cmake"
    )
endfunction()

# The assert macro itself (asserts forced on in its source file, so it runs in every preset).
bytee_anim_add_death_case(assert_failure
    "tests[/\\\\]death[/\\\\]assert_failure.cpp:18: in '[^']*assert_failure[^']*'.*condition: joint < count.*message:   joint 7 out of range [[]0, 4[)]")

# Asserts inside the compiled library fire only when the library is built with asserts on: ON, OFF, or AUTO — on unless
# NDEBUG, which CMake's default flags define in every configuration but Debug. Single-config generators register only
# the cases that can fire; multi-config ones register them all and disable them in configurations without asserts.
if(BYTEE_ANIM_ASSERTS STREQUAL "AUTO")
    set(library_asserts "$<CONFIG:Debug>")
else()
    set(library_asserts "$<BOOL:${BYTEE_ANIM_ASSERTS}>")
endif()
get_property(multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)

function(bytee_anim_add_library_death_case name expected)
    if(multi_config)
        bytee_anim_add_death_case(${name} "${expected}")
        set_tests_properties(bytee_anim_death_tests.${name} PROPERTIES DISABLED "$<NOT:${library_asserts}>")
    elseif(BYTEE_ANIM_ASSERTS STREQUAL "ON" OR (BYTEE_ANIM_ASSERTS STREQUAL "AUTO" AND CMAKE_BUILD_TYPE STREQUAL "Debug"))
        bytee_anim_add_death_case(${name} "${expected}")
    endif()
endfunction()

bytee_anim_add_library_death_case(pose_size_mismatch
    "condition: pose.joint_count[(][)] == count.*message:   pose has 1 joints, skeleton 2")
bytee_anim_add_library_death_case(model_output_size_mismatch "message:   model output has 1 entries, skeleton 2 joints")
bytee_anim_add_library_death_case(blend_pose_size_mismatch "message:   poses have 1 and 2 joints")
bytee_anim_add_library_death_case(blend_mask_size_mismatch "message:   mask has 3 joints, poses 2")
bytee_anim_add_library_death_case(add_pose_delta_size_mismatch "message:   poses have 2 and 1 joints")
bytee_anim_add_library_death_case(joint_out_of_range "message:   joint 1 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(subtree_end_out_of_range "message:   joint 5 out of range [[]0, 3[)]")
bytee_anim_add_library_death_case(clip_pose_mismatch "message:   pose has 1 joints, clip 'walk' 2")
bytee_anim_add_library_death_case(clip_joint_out_of_range "message:   joint 4 out of range [[]0, 2[)]")
bytee_anim_add_library_death_case(find_feet_other_skeleton "message:   clip 'walk' was built for another skeleton")
bytee_anim_add_library_death_case(detect_contacts_other_skeleton "message:   clip 'run' was built for another skeleton")
bytee_anim_add_library_death_case(inertializer_pose_mismatch "message:   pose has 1 joints, inertializer 2")
bytee_anim_add_library_death_case(inertializer_halflife_not_positive
    "message:   inertialization halflife -0.5 is not positive")
bytee_anim_add_library_death_case(motion_other_builder "message:   blend: motions of another builder")
bytee_anim_add_library_death_case(additive_other_builder "message:   additive: motions of another builder")
bytee_anim_add_library_death_case(blend_space_other_builder "message:   blend_space: motions of another builder")
bytee_anim_add_library_death_case(blend_empty_motion "message:   blend: empty motion")
bytee_anim_add_library_death_case(additive_empty_motion "message:   additive: empty motion")
bytee_anim_add_library_death_case(program_clip_slot_out_of_range "message:   clip slot 1 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(program_param_name_out_of_range "message:   parameter 3 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(param_of_other_program "message:   parameter 1 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(clip_time_slot_out_of_range "message:   clip slot 2 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(evaluate_pose_mismatch "message:   pose has 1 joints, program 2")
bytee_anim_add_library_death_case(blend_space_out_of_range "message:   blend space 1 out of range [[]0, 1[)]")
bytee_anim_add_library_death_case(blend_space_weights_too_few "message:   1 weights for 3 samples")
bytee_anim_add_library_death_case(clip_weights_too_few "message:   1 weights for 2 clips")
bytee_anim_add_library_death_case(goal_of_another_kind "message:   goal 0 is of another kind")
bytee_anim_add_library_death_case(layer_out_of_range "message:   layer 2 out of range [[]0, 0[)]")

# The benchmarks run as a test in quick mode (small workloads, one run): judged by exit code only.
if(TARGET bytee_anim_benchmarks)
    add_test(NAME bytee_anim_benchmarks.quick COMMAND bytee_anim_benchmarks --quick)
    set_tests_properties(bytee_anim_benchmarks.quick PROPERTIES LABELS benchmark)
endif()
