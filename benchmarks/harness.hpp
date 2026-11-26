#pragma once

// The benchmark harness: times a function a few times, prints the best run per unit of work, and keeps every
// function's result observable so the optimizer cannot drop the measured work.

#include <bytee/anim/pose.hpp>

#include <algorithm>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <string_view>
#include <type_traits>
#include <utility>

namespace bytee::benchmarks {

// A measured function: does the work once and returns a value computed from its results (a checksum).
template <class Function_>
concept Benchmark = std::invocable<Function_&> && std::convertible_to<std::invoke_result_t<Function_&>, float>;

// Nanoseconds one call of `function` takes.
template <std::invocable Function_>
[[nodiscard]] double nanoseconds_of(Function_&& function) {
    const auto start = std::chrono::steady_clock::now();
    std::forward<Function_>(function)();
    const std::chrono::duration<double, std::nano> elapsed = std::chrono::steady_clock::now() - start;
    return elapsed.count();
}

class Harness {
private:
    bool quick_;
    int runs_;
    volatile float sink_ = 0.0f; // every benchmark's results end here

public:
    // `quick`: fewer runs and smaller workloads, for automated runs (ctest).
    explicit Harness(bool quick) noexcept
        : quick_(quick)
        , runs_(quick ? 1 : 5) {}

    [[nodiscard]] bool quick() const noexcept { return quick_; }
    // A workload size: `full` normally, `small` in quick mode.
    [[nodiscard]] std::size_t size(std::size_t full, std::size_t small) const noexcept { return quick_ ? small : full; }
    [[nodiscard]] int runs() const noexcept { return runs_; }

    // Runs `function` runs() times and prints the best run in nanoseconds per `unit` (`units` of them per run).
    template <Benchmark Function_>
    void measure(std::string_view name, std::size_t units, std::string_view unit, Function_&& function) {
        double best = std::numeric_limits<double>::max();
        for (int run = 0; run < runs_; ++run) {
            best = std::min(best, nanoseconds_of([&] { keep(static_cast<float>(function())); }));
        }
        report(name, best / static_cast<double>(units), unit);
    }

    // Makes `value` observable (benchmarks timing several phases themselves call this with their checksum).
    void keep(float value) noexcept { sink_ = sink_ + value; }

    // Prints one result line (for benchmarks timing several phases themselves): name, nanoseconds per unit, unit.
    static void report(std::string_view name, double nanoseconds, std::string_view unit) noexcept {
        std::printf("%-34.*s %8.2f ns/%.*s\n", static_cast<int>(name.size()), name.data(), nanoseconds,
                    static_cast<int>(unit.size()), unit.data());
    }
};

// A value depending on a pose's first and last joints (every channel), for benchmark checksums.
[[nodiscard]] inline float checksum(const anim::Pose& pose) noexcept {
    const std::size_t last = pose.joint_count() - 1;
    return pose.translations()[0].y + pose.rotations()[last].w + pose.scales()[last].x + pose.stiffness()[last];
}

} // namespace bytee::benchmarks
