# ByteAnimation

Character animation for the ByteEngine family in C++23 (namespace `bytee::anim`): skeletons, clips, a composable
pose algebra, smooth transitions, goals (IK) and physics-driven animation — every pose carries a per-joint
stiffness that drives a powered ragdoll. The core depends only on
[ByteMath](https://github.com/guardeat/ByteMath); the physics module on
[BytePhysics](https://github.com/guardeat/BytePhysics).

```cpp
#include <bytee/anim/anim.hpp>
#include <bytee/anim/gltf.hpp>

#include <cstdio>

namespace anim = bytee::anim;

int main() {
    // The Khronos sample model "Fox": its clips are Survey (standing), Walk and Run.
    const anim::Result<anim::GltfAsset> fox = anim::import_gltf("Fox.glb");
    if (!fox) {
        std::fprintf(stderr, "%s\n", fox.error().message.c_str());
        return 1;
    }

    // Describe the motion once: standing, walking and running, blended by "speed". Every fox can share the program.
    anim::MotionBuilder m{fox->skeleton};
    const anim::ParamId speed = m.param("speed");
    const anim::Result<anim::Program> locomotion = m.compile(m.blend_space(
        speed, {{0.0f, m.clip(fox->clips[0])}, {1.5f, m.clip(fox->clips[1])}, {4.0f, m.clip(fox->clips[2])}}));
    if (!locomotion) {
        std::fprintf(stderr, "%s\n", locomotion.error().message.c_str());
        return 1;
    }

    anim::Character hero{fox->skeleton};
    if (!hero.play(*locomotion)) { // later play() calls switch at once and fade smoothly
        return 1;
    }
    for (int frame = 0; frame < 120; ++frame) {
        hero.set("speed", static_cast<float>(frame) / 30.0f); // speeds up from standing to running
        hero.update(1.0f / 60.0f);
        // hero.pose(): the joints to draw; hero.events(): footsteps and clip events of this frame
    }
}
```

## Use
```cmake
include(FetchContent)
FetchContent_Declare(ByteAnimation
    GIT_REPOSITORY https://github.com/guardeat/ByteAnimation.git
    GIT_TAG main   # better: pin a commit
)
FetchContent_MakeAvailable(ByteAnimation)        # or add_subdirectory(ByteAnimation)
target_link_libraries(my_game PRIVATE bytee::anim_importer)   # the core (bytee::anim) and the glTF importer
```
Physics-driven characters (`<bytee/anim/physical_character.hpp>`): also link `bytee::anim_physics` and
`bytee::physics_jolt`. Not needed: configure with `-DBYTEE_ANIM_BUILD_PHYSICS=OFF -DBYTEE_ANIM_BUILD_PHYSICS_JOLT=OFF`,
and neither BytePhysics nor Jolt is fetched.

Requirements: CMake 3.25+ and a C++23 compiler with `std::expected` (Apple Clang 16+, Clang 17+, GCC 13+, MSVC 2022
17.6+). ByteMath, BytePhysics and (for the samples) ByteGPU, ByteRender and BytePlatform are fetched; directories of those names next to
ByteAnimation are used instead of fetching.

## Build, test, samples
```sh
cmake --preset release && cmake --build --preset release && ctest --preset release
./build/release/bin/01_clip_player          # CesiumMan, Fox, ... with a timeline
./build/release/bin/02_fox_hunt
./build/release/bin/03_ball_toss            # physics: characters are hit, fall and get up
```
The samples need Vulkan ([setup](https://github.com/guardeat/ByteGPU#setup)); without its shader compiler
(`glslangValidator`) they are left out and everything else builds.

Moved the directory? CMake's caches record absolute paths: configure once with `cmake --fresh --preset <preset>` (CMake
older than 3.30: delete `build/`).


- Rules: [`CLAUDE.md`](CLAUDE.md)
- Design: [`docs/architecture.md`](docs/architecture.md)
- Plan: [`docs/roadmap.md`](docs/roadmap.md)

## License
MIT — see [LICENSE](LICENSE).
