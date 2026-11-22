bytee_anim_fetch_doctest()

add_executable(bytee_anim_tests
    main.cpp
    test_archive.cpp
    test_clip.cpp
    test_config.cpp
    test_config_disabled.cpp
    test_error.cpp
    test_pose.cpp
    test_skeleton.cpp
)
target_include_directories(bytee_anim_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(bytee_anim_tests PRIVATE bytee_anim_doctest)
bytee_anim_configure_target(bytee_anim_tests)
add_test(NAME bytee_anim_tests COMMAND bytee_anim_tests)

# Importer tests on the Khronos glTF sample models, downloaded into the build tree (never committed) at a pinned
# commit and verified by SHA-256. A matching file is not downloaded again.
if(BYTEE_ANIM_BUILD_IMPORTER)
    set(assets_dir "${PROJECT_BINARY_DIR}/test_assets")
    set(assets_url "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/e124e8d8d7330a5372bc2b4d00d39a4a9d7997ea/Models")
    foreach(asset IN ITEMS
            "CesiumMan:b7001eaeea8254bd44773bcd247e78696d94169388fbb2a1800fc69434e777d9"
            "Fox:d97044e701822bac5a62696459b27d7b375aada5de8574ed4362edbba94771f7"
            "RiggedFigure:d6be85417d3e256861ee733eea6916093a7af7c79c16366181fd8abcaeb38cf5"
            "RiggedSimple:3a79dabb67bb0cd598a18d08b954d9d357c27c30672f82ef5d3f4e7fe6ca3401")
        string(REPLACE ":" ";" parts "${asset}")
        list(GET parts 0 model)
        list(GET parts 1 sha256)
        file(DOWNLOAD "${assets_url}/${model}/glTF-Binary/${model}.glb" "${assets_dir}/${model}.glb"
            EXPECTED_HASH SHA256=${sha256} TLS_VERIFY ON STATUS status)
        list(GET status 0 status_code)
        if(NOT status_code EQUAL 0)
            message(FATAL_ERROR "downloading test model ${model} failed: ${status}")
        endif()
    endforeach()
    target_sources(bytee_anim_tests PRIVATE test_gltf.cpp)
    # The importer brings bytee::anim; linking both directly would list the core library twice (a linker warning).
    target_link_libraries(bytee_anim_tests PRIVATE bytee::anim_importer)
    target_compile_definitions(bytee_anim_tests PRIVATE "BYTEE_ANIM_TEST_ASSETS=\"${assets_dir}\"")
else()
    target_link_libraries(bytee_anim_tests PRIVATE bytee::anim)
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
endif()
