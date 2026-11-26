// ByteAnimation micro-benchmarks: per-joint cost of the per-frame work, for a crowd sharing one skeleton.
//   bytee_anim_benchmarks [--quick]   (--quick: smaller workloads and one run, for automated runs: ctest)
// Build with the release preset for meaningful numbers. Each benchmark runs 5 times; the best run is printed.

#include "suites.hpp"

#include <cstdio>
#include <string_view>

namespace benchmarks = bytee::benchmarks;

int main(int argc, char** argv) {
    const bool quick = argc > 1 && std::string_view{argv[1]} == "--quick";
    if (argc > 2 || (argc == 2 && !quick)) {
        std::fprintf(stderr, "usage: bytee_anim_benchmarks [--quick]\n");
        return 2;
    }
    benchmarks::Harness harness{quick};
    benchmarks::Scene scene{harness.size(10'000, 100)};
    std::printf("ByteAnimation benchmarks, %zu characters x %zu joints\n", scene.characters, benchmarks::k_joints);

    benchmarks::run_core(harness, scene);
    benchmarks::run_pose(harness, scene);
    benchmarks::run_motion(harness, scene);
    benchmarks::run_goals(harness, scene);
    benchmarks::run_archive(harness, scene);
#ifdef BYTEE_ANIM_BENCHMARK_PHYSICS
    benchmarks::run_physics(harness);
#endif
    return 0;
}
