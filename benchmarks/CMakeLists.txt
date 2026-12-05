# Micro-benchmarks, one source file per module (bytee_anim_benchmarks [--quick]); registered in ctest from
# tests/CMakeLists.txt as bytee_anim_benchmarks.quick.
add_executable(bytee_anim_benchmarks
    main.cpp
    scene.cpp
    bench_archive.cpp
    bench_core.cpp
    bench_goals.cpp
    bench_motion.cpp
    bench_pose.cpp
)
# The physics benchmarks link the physics module and BytePhysics' Jolt implementation (which bring the core).
if(BYTEE_ANIM_BUILD_PHYSICS_JOLT)
    target_sources(bytee_anim_benchmarks PRIVATE bench_physics.cpp)
    target_link_libraries(bytee_anim_benchmarks PRIVATE bytee::anim_physics bytee::physics_jolt)
    target_compile_definitions(bytee_anim_benchmarks PRIVATE BYTEE_ANIM_BENCHMARK_PHYSICS)
else()
    target_link_libraries(bytee_anim_benchmarks PRIVATE bytee::anim)
endif()
bytee_anim_configure_target(bytee_anim_benchmarks)
