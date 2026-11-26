# ByteAnimation — Project Rules

ByteAnimation is a professional character animation library in C++23 for the ByteEngine family (namespace
`bytee::anim`): skeletons, clips, a composable pose algebra, smooth transitions, goals (IK) and **physics-driven
animation** — every pose carries a per-joint stiffness that drives a powered ragdoll (Jolt). It is easy to use, fast,
and standalone: the core depends only on ByteMath. **Performance is a primary goal.**

- Design: `docs/architecture.md`
- Plan: `docs/roadmap.md`

## Workflow
1. One roadmap step at a time. Never implement beyond the current step.
2. Plan the step before coding it; discuss design changes first, update `docs/architecture.md`, then implement.
3. Every step ends with a from-scratch build of **every preset** (`debug`, `release`, `asan`, `tsan`), tests
   passing, benchmarks building, samples running (once they exist), `format_check` clean — then **one commit**.
   Judge every stage by its **exit code**, not only by searching logs for warnings.
4. If a step reveals a problem with an earlier decision, stop and raise it — never silently work around it.

## Zero-noise policy (100% clean)
- Configure, build, link and tests produce **zero warnings** (compiler, linker, CMake, third-party build scripts).
- Running tests, benchmarks and samples produces no output beyond their own results.
- Fix root causes. Suppressing a message is only acceptable when it is provably harmless, and is documented where done.
- Code touching object lifetimes is verified under ASan+UBSan; anything claiming thread safety also under TSan.

## Architecture rules (non-negotiable)
1. Layering: `bytee::math` (ByteMath) ← `anim` core ← `anim_physics` (engine-independent: `PhysicsBackend`,
   `PhysicalCharacter`) ← `anim_physics_jolt` (Jolt behind the backend) ← tools / samples / user code. Lower layers
   never include higher ones. The core has **no dependency besides ByteMath and the standard library**; only
   `anim_physics_jolt` knows Jolt.
2. Third-party code (Jolt, cgltf, ByteRender, doctest) is linked `PRIVATE` to the module that needs it and never
   appears in core headers. **ByteRender is used only by samples and visual tests**; it does not depend on ByteMath
   or ByteAnimation.
3. **No static classes, no singletons, no global mutable state.** Every object is an instance. Sole exception: Jolt's
   process-wide registry in the physics module, hidden behind a reference-counted lease (architecture §10).
4. **Shared data is immutable; per-character state is small.** Skeletons, clips and compiled pose programs are built
   once, never change, and are shared (by reference) across characters and threads. Each character owns only its
   instance state (times, weights, poses).
5. Poses are structure-of-arrays (translations, rotations, scales, stiffness), joints ordered **parents first**, so
   local → model is a single forward pass.
6. **A pose is transform + stiffness per joint.** Every operation that produces or combines poses defines what it
   does to stiffness.
7. No virtual dispatch on hot paths. Polymorphism in pose programs is data (compiled instructions), not vtables.
   Documented exception: `PhysicsBackend` — two virtual calls per physical character per frame (`drive`, `read`),
   each carrying the whole ragdoll, at the frame boundary (architecture §10).
8. Data errors (bad files, invalid hierarchies) return `Result<T>` (`std::expected<T, Error>`); programmer errors
   assert.

## Code organization (enforced in review)
1. **Public headers carry only the public API.** Internal types live in `include/bytee/anim/detail/` (namespace
   `bytee::anim::detail`, needed by inline code or templates) or in private headers under `src/`. A user reading a
   public header sees what they can use, nothing else.
2. **No parallel arrays where a struct fits.** A record (a parameter's name and initial value, a blend space's
   samples) is a struct; collections hold structs. Structure-of-arrays is reserved for hot per-joint data (`Pose`,
   clip channels) and is documented where used.
3. **No sentinel values.** "None" is `std::optional`, an empty span, or a strong id's explicit invalid state — never a
   bare `0xFFFF` / `-1`.
4. **Strong ids for handles that cross APIs** (`ParamId`, `MaskId`, `GoalId`, `LayerId`: `Id<Tag_>`, one tag type
   per kind; other modules declare their own tags): distinct types, not interchangeable integers. Positional indices
   enumerated by a count stay plain integers: `JointIndex` (it indexes the hot per-joint arrays directly), clip slots
   and blend spaces.
5. **One implementation per rule.** Validation, instruction interpretation and binary I/O each exist once and are
   shared; copying logic between files is a bug.
6. **Small units.** Guidelines: a file ≤ ~300 lines, a function ≤ ~50 lines, one responsibility per class. Split by
   responsibility, never arbitrarily.
7. **Friends only for builder → product and serializer → data**; otherwise construct from a data struct.
8. **Don't churn good code.** Refactors change what is hard to read, duplicated or fragile — not what already
   reads well.

### Glossary (use these words consistently)
| Term | Meaning |
|---|---|
| joint | one node of a skeleton (`JointIndex`) |
| pose | a transform + stiffness per joint (`Pose`) |
| clip | immutable keyframe animation for one skeleton (`Clip`) |
| channel | one property of every joint in a clip: translation, rotation, scale or stiffness |
| track | the keys of one channel for one joint |
| key | a time and a value |
| annotations | a clip's contacts, sync markers and events |
| phase | position within a clip's cycle, from its sync markers |
| motion | a node of a description built with `MotionBuilder` |
| program | a compiled motion (`Program`, immutable, shared) |
| program state | one character's clocks and parameters for a program (`ProgramState`) |
| clip slot | one use of a clip inside a program (it has its own clock) |
| blend space | a node blending samples by parameter values |
| sample | one entry of a blend space (a position and a motion) — never "sample" for sampling a clip inside programs |
| layer | a program played over a character's base motion |
| ragdoll | a character's physics bodies, one per part (a joint with a body), and the constraints between them |
| backend | a physics engine behind `PhysicsBackend` (`JoltWorld`, `JoltBackend`, or the user's own) |
| physical character | a character whose pose drives a ragdoll and reacts: hit, falling, lying, getting up (`PhysicalCharacter`) |

## Performance rules
- No heap allocation, exceptions, RTTI, virtual calls or locks while evaluating a frame (sampling, blending,
  local → model, solving). Buffers are allocated when a character is created, then reused.
- Data lives in contiguous arrays; hot loops walk them linearly.
- Asserts compile out in Release. Release builds use LTO.
- Measure before and after optimizations that complicate code; keep benchmarks in `benchmarks/`.

## Error handling
- The library never throws.
- Fallible operations return `Result<T>`; create errors with `make_error(ErrorCode::X, "message {}", args...)`.
- Programmer errors: `BYTEE_ANIM_ASSERT(condition, "message {}", args...)` — on in Debug, compiled out otherwise
  (`BYTEE_ANIM_ASSERTS`: `AUTO` / `ON` / `OFF`).
- No `dynamic_cast` / `typeid`.

## Code style
- Types, classes, enums, concepts: `PascalCase` — `Skeleton`, `Pose`, `JointIndex`, `ErrorCode::InvalidData`
- Functions, variables: `snake_case` — `joint_count()`, `find_joint()`, `to_model()`
- **Template parameters: `PascalCase_` (trailing underscore)** — `template <class Function_>`
- Private members: trailing underscore — `parents_`. Public fields of plain structs: plain — `desc.name`
- Constants: `k_` prefix — `k_no_parent`
- Macros: `BYTEE_ANIM_` prefix, `UPPER_SNAKE_CASE`
- Namespaces (all lowercase): `bytee::anim`, internals in `bytee::anim::detail`; ByteMath as `bytee::math`
  (`namespace math = bytee::math;` in sources is fine).
- Files: `snake_case.hpp` / `.cpp`, one main type per file; public headers under `include/bytee/anim/`, sources in
  `src/`. CMake modules: `snake_case.cmake`.
- Formatting enforced by `.clang-format` (the ByteRender style: 4 spaces, 120 columns). Warnings are errors.
- Comments: plain `//`, explaining why and contracts; no Doxygen markup.

### Class / struct layout
In this order, omitting empty sections:
```cpp
class Example {
public:   // 1. public types: nested types and `using` aliases used outside the class
private:  // 2. member variables, plus private nested types used only internally
public:   // 3. public functions: constructors, destructor, operators, methods
private:  // 4. private functions, private constructors, friend declarations
};
```
Plain-data structs list their fields first, then any functions.

## Modern C++ (C++23)
- `std::string_view` for non-owning strings; `std::format` for messages; `std::span` instead of pointer + count.
- `std::expected` (as `Result<T>`) for fallible operations.
- `enum class` always. `[[nodiscard]]`, `constexpr`, `noexcept` where they apply. Designated initializers for
  descriptor structs.
- `std::source_location` instead of `__FILE__` / `__LINE__`.
- No owning raw pointers or naked `new`/`delete`.
- Templates when they are the right fit, **always constrained with concepts**.

## Platforms & toolchain
- C++23 with `std::expected`: Apple Clang 16+, Clang 17+ (libc++ or libstdc++ 12+), GCC 13+, MSVC 2022 (17.6+).
- Minimum CMake 3.25. ByteMath from the sibling directory (`BYTEE_ANIM_BYTEMATH_DIR`). Other dependencies via
  `FetchContent`, pinned by version and SHA-256.
