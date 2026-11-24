# ByteAnimation — Refactor Plan (for approval)

Source: three read-only audits (core library; physics + backend design; tests, importer, samples, build) run on
2026-11-24 after Step 14, plus what the Fox Hunt sample exposed. Every item below was checked against the code.

Rules for the whole refactor: one phase = one commit (large phases may split into numbered commits R4a, R4b…), every
commit passes the full gate (four presets from scratch, tests, benchmarks build, samples run, `format_check`), and
**no behaviour changes without a test that pins the old behaviour first** (phase R0).

---

## Decisions needed before starting

| # | Decision | Recommendation |
|---|----------|----------------|
| D1 | The physics backend is an interface (`PhysicsBackend`): **2 virtual calls per character per frame** (`drive`, `read`), each carrying spans for the whole ragdoll. This is a documented exception to architecture rule 7 ("no virtual dispatch on hot paths"). | Accept. The calls are at the frame boundary (not inside sampling/blending/solving), O(1) per character, and benchmarked in R4. |
| D2 | Rename `Reactions` → `PhysicalCharacter` and make `PhysicsWorld` / `Ragdoll` internal to the Jolt adapter. | Accept (users program against animation concepts only). |
| D3 | Strong ids per module: change `Id<IdKind>` (one core enum) to `Id<Tag_>` with tag types, so physics defines `PartId` / `RagdollHandle` without adding physics names to the core. | Accept. |
| D4 | Compile Jolt with optimizations in Debug builds (our code stays `-O0`). Debug physics steps currently cost ~5–15 ms; Fox Hunt in Debug spiked to 105 ms. | Accept (documented in the dependencies module). |
| D5 | Split the single test executable per module (`core`, `importer`, `physics`, `physics_jolt`) with doctest `TEST_SUITE`s and per-suite ctest entries. | Accept. |
| D6 | Samples' shared code gets namespaced includes (`#include <bytee/samples/scene_pass.hpp>`) to avoid clashing with ByteRender's `samples/common`. | Accept. |

---

## R0 — Safety net (tests first, no library changes)
1. `tests/support/`: one `joint(skeleton, name)` with `REQUIRE` (today 8 copies, 7 dereference an empty optional on
   a typo), `model_of`, `max_rotation_error`, a physics `Scene` fixture; integer frame loops (no `t += dt` drift);
   named tolerances with their derivation (e.g. motor sag `g / (2πf)²`).
2. Pin current behaviour that later phases touch: ragdoll destruction removes bodies and the root anchor; two ragdolls
   in one world; joints without a part follow their part; step cap (8 per call) and leftover time; arm hinges and the
   `forward` bend direction; `Facing::Down`; `set_placement`; hits while Falling / GettingUp; `fall()` from GettingUp;
   zero `get_up_time` / `recovery_time`; centimeter rigs (`meters_per_unit`, `total_mass`).
3. **Zero-allocation test** (a separate executable replacing `operator new` with a counter): `Character::update`,
   `ProgramState::evaluate`, `Goals::apply`, `Ragdoll::drive` + `read_pose` allocate nothing — the core performance
   rule is untested today.
4. **Threading test**: N characters on M threads sharing one `Program` and its clips (TSan currently checks nothing
   concurrent).
5. Test hygiene: unique temp file names (presets race on one path today), split executables per module (D5).

## R1 — Core: one implementation per rule
1. Skeleton/clip match: one predicate (`Clip::is_for(skeleton)`, `Program::is_for`) replacing five hand-written
   fingerprint checks with three different outcomes; policy: `Result` at API entry points, asserts inside.
2. Skeleton validation once: `SkeletonBuilder::build` validates rest transforms (today `save()` can write a skeleton
   `load_skeleton()` rejects); archive reuses it.
3. One `detail::wrap(value, period)` (three copies today, guards differ); `subtree_mask` via `subtree_end`; an
   `is_root(joint)` helper instead of repeated `k_no_parent` compares.
4. Public headers: no `namespace math = bytee::math;` (key.hpp, skeleton.hpp); `ClipClocks` / `SlotRange` move to
   `src/` (out-of-line accessors); `friend class ProgramState` replaced by a `data()` accessor.
5. Split `SkeletonBuilder::build` (~72 lines) and `detect_contacts` (~58); `find_feet` magic numbers into
   `ContactOptions`; remove `crossed()`'s dead parameter; `[[nodiscard]]` on `play`, `add_layer`, `add_goal`,
   `Goals::add`.

## R2 — Core: API shape
1. `Character` movable (today copy is deleted and move suppressed: no `std::vector<Character>`).
2. Layers: strong `LayerId`; one mask validation shared with `MotionBuilder::mask` (range not checked today); remove
   or use the dead `Layer::name`; validate `weight`.
3. Goals: split fixed setup (chains, pelvis, legs) from per-frame settings (target, weight, ground); typed accessors
   instead of a mutable `Goal&` (resizing `legs` today breaks the scratch buffers); per-kind state in a matching
   variant instead of a `FootState` in every entry.
4. `CharacterEvent` as a variant of payloads (clip event / contact change) instead of a kind tag with half-empty
   fields. `Weight` as `std::variant<float, Param>`.
5. Glossary: `ProgramState::sync_phase` → `cycle`; strong ids for slots / sync spaces / blend spaces crossing the API;
   one id naming convention (`ParamId` vs `Param` — CLAUDE.md and code disagree).
6. Per-frame cost (measured first): the extra full-pose copy in `Program::evaluate`; `play()` of the same program
   reallocating its state; `Character::set(name)` string search → cached `ParamId` overload.

## R3 — Physics: clean in place (no API change yet)
1. `validate_ragdoll_desc` (one function, separate from Jolt building): duplicate joints, more than one root, parent
   part not an ancestor, mass / radius ≤ 0, limits.
2. Separate the pose math (`detail::RagdollRig`: part ↔ joint maps, world transforms, relative rotations, mass) from
   the Jolt calls in `Ragdoll::drive` / `read_pose` / `set_pose` — the seam for R4.
3. One place for each default (time step written 3×, motor settings 2×); errors instead of silent fixes (time step
   ≤ 0, ignored `CreateAndAddBody` result, "out of bodies" reported as `InvalidArgument`).
4. **Sleeping**: a Lying character with muscle tone keeps every body awake forever (`drive` calls `Activate()` every
   frame); fall back to motors off once settled, or activate only when targets change. (Fox Hunt corpses never slept.)
5. Doc/code mismatches: capsule length (`L + r`, docs say joint to child), `step()` cap, `fall()` from GettingUp,
   architecture §2 layering, roadmap step 13 sample controls.

## R4 — Physics: translation layer (D1–D3)
```
bytee::anim               core
bytee::anim_physics       backend-agnostic: make_ragdoll_desc, validate, RagdollRig, PhysicalCharacter,
                          PhysicsBackend (interface)                       — depends on bytee::anim only
bytee::anim_physics_jolt  JoltWorld (standalone world: ground, boxes, step), JoltBackend (a game's own
                          JPH::PhysicsSystem, no runtime lease)            — Jolt linked PRIVATE
```
User API (sketch):
```cpp
auto fox = PhysicalCharacter::create(backend, skeleton, pose, placement, {.meters_per_unit = 0.0125f});
fox->hit(joint, impulse);  fox->fall();  fox->get_up();
fox->update(animated_pose, dt);   world.step(dt);   fox->read_pose(pose);
```
Backend (per ragdoll, span-based, does not step — whoever owns the world steps it):
```cpp
class PhysicsBackend {
public:
    virtual ~PhysicsBackend() = default;
    virtual Result<RagdollHandle> create_ragdoll(const RagdollBuild&) = 0;   // parts, limits; root anchored
    virtual void destroy_ragdoll(RagdollHandle) noexcept = 0;
    virtual void drive(RagdollHandle, const RagdollDrive&) noexcept = 0;     // joint targets + root target, 1 call
    virtual RagdollMotion read(RagdollHandle, std::span<math::Transform>) const noexcept = 0;   // 1 call
    virtual void teleport(RagdollHandle, std::span<const math::Transform>) noexcept = 0;
    virtual void add_impulse(RagdollHandle, PartId, math::Vec3) noexcept = 0;
};
```
Steps: R4a interface + `JoltWorld` implementing it inside the current target; R4b split targets; R4c
`PhysicalCharacter` (merged options: `meters_per_unit` and `forward` given once), `Ragdoll` internal, sample and game
moved over; R4d `FakeBackend` in tests — Reactions logic tested exactly without Jolt (hit dips, knock-down threshold,
settle timing, get-up blend, facing, gating); a smaller Jolt integration suite remains; R4e `JoltBackend` for an
external `PhysicsSystem` (does not replace Jolt's trace / factory; configurable object layer); R4f benchmark of
`update` + `read_pose` per character before and after.

## R5 — Importer
1. Bug: duplicate node names (`a`, `a_2`, `a`) produce `a_2` twice and a valid file is rejected.
2. Parallel per-node arrays with an empty-string sentinel → one `NodeRecord`; shared `to_mat4(const float*)`;
   `import_animation` (~50 lines, three near-identical branches) → one templated track helper; one error-prefix helper.
3. Tests with small inline glTF files: invalid / corrupt files, duplicate and unnamed nodes, step and cubic channels,
   files without skins.

## R6 — Tests and benchmarks: breadth
1. Property tests (support/random.hpp is barely used): `blend(a,b,0)=a`, `blend(a,b,1)=b`, symmetry, zero mask,
   `add_pose_delta(base, ref, ref) = base`, stiffness stays in [0,1]; inertializer continuity and decay; blend-space
   weights sum to 1 for random parameters.
2. Archive: events through save/load (the reason for format v3 — untested); real v1/v2/v3 golden blobs in
   `tests/data/`; `save(load(save(x)))` byte-identical; fuzz loops also check loaded invariants.
3. The untested public API from the audit (≈25 functions: `blend_poses` directly, `Clip::sample_joint`,
   `with_annotations`, `Program::clip`, `Character::layer_state`, `set_halflife`, …).
4. Death tests: one executable with a case argument, covering the important asserts (4 of ~60 today).
5. Benchmarks: split per module, registered in ctest (`--quick`, label `benchmark`), covering the inertializer,
   blending, foot placement, synced blend spaces, layers, ragdoll drive, physical characters and archive loading.

## R7 — Samples
1. `samples/common` as a library with namespaced includes (D6): `ScenePass` (done for Fox Hunt), skinning, offscreen
   screenshots (done), `run_windowed(...)` owning window / swapchain / frame loop / HUD (~100 lines out of each
   `main`), common options (`--frames`, `--screenshot`, `--time`, model discovery), cameras.
2. `01_clip_player`: split `Player` (clip playback, physics, look-at, debug lines); `main` slimmed.
3. Fox Hunt on `PhysicalCharacter` (R4) — the game becomes the integration test of the new API.

## R8 — Build and docs
1. Jolt optimized in Debug (D4); test assets download behind an option (configure fails offline today); the tests'
   assert-state detection via generator expressions (wrong under multi-config generators).
2. CLAUDE.md (layering with `anim_physics_jolt`, the D1 exception, id convention), architecture §2/§7/§10/§12 drift,
   glossary additions (physical character, backend).

---

## Order and parallelism
R0 → R1 → R2 → R3 → R4 are sequential (each builds on the last). R5 (importer) and R6.2–R6.5 can run in parallel
with R1–R3 in separate git worktrees (agents), merged one at a time through the full gate. R7 follows R4; R8 closes.
