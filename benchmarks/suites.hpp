#pragma once

// The benchmark suites, one per module; main() runs them in this order.

#include "harness.hpp"
#include "scene.hpp"

namespace bytee::benchmarks {

// Sampling, programs, the character frame, goals and local -> model (bench_core.cpp).
void run_core(Harness& harness, Scene& scene);
// The pose algebra and the inertializer on their own (bench_pose.cpp).
void run_pose(Harness& harness, Scene& scene);
// Synced blend spaces and layered characters (bench_motion.cpp).
void run_motion(Harness& harness, Scene& scene);
// Foot placement (bench_goals.cpp).
void run_goals(Harness& harness, Scene& scene);
// Loading clips from the runtime format (bench_archive.cpp).
void run_archive(Harness& harness, const Scene& scene);
// Physical characters in a Jolt world (bench_physics.cpp; only with BYTEE_ANIM_BUILD_PHYSICS_JOLT).
void run_physics(Harness& harness);

} // namespace bytee::benchmarks
