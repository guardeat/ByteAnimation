// Loading clips from the runtime format (validated as untrusted input).

#include "suites.hpp"

#include <bytee/anim/archive.hpp>

#include <cstddef>
#include <vector>

namespace bytee::benchmarks {

void run_archive(Harness& harness, const Scene& scene) {
    const std::vector<std::byte> bytes = anim::save(scene.clip);
    const std::size_t loads = harness.size(1'000, 50);
    harness.measure("load_clip (100 tracks, 61 keys)", loads, "clip", [&] {
        float sum = 0.0f;
        for (std::size_t i = 0; i < loads; ++i) {
            const anim::Result<anim::Clip> clip = anim::load_clip(bytes, scene.skeleton);
            sum += clip->duration();
        }
        return sum;
    });
}

} // namespace bytee::benchmarks
