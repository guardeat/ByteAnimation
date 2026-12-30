# ByteAnimation — Roadmap

One step per prompt. Each step: plan → implement → from-scratch build of every preset, tests, benchmarks build,
samples run (zero noise) → one commit.

## Phase 0 — Foundation
- [x] **Step 0 — Rules & design.** `CLAUDE.md`, `docs/architecture.md`, `docs/roadmap.md`. Decisions: compiled
  C++23 library `bytee::anim`; core depends only on ByteMath; pose = transform + stiffness; code-first pose algebra
  compiled to shared programs; inertialization by default; Jolt in a separate physics module; ByteGPU only in
  samples.
- [x] **Step 1 — Build system.** CMake (static `bytee::anim`, ByteMath from the sibling directory), presets
  (debug / release / asan / tsan), warnings as errors, LTO, sanitizers, `format` / `format_check`, doctest and
  death-test harness, `config.hpp` (`BYTEE_ANIM_ASSERT`), `error.hpp` (`Result<T>`).
- [x] **Step 2 — Skeleton & pose.** `SkeletonBuilder` → `Skeleton` (validation, parents-first sort, name lookup),
  `Pose` (SoA + stiffness), local → model. Tests, benchmark of local → model.

## Phase 1 — See something move
- [x] **Step 3 — Clips.** Keyframe tracks (translation / rotation / scale / stiffness), sampling into a pose, loop /
  clamp. Tests.
- [x] **Step 4 — Importer.** glTF (cgltf) → skeleton, skins, clips (`bytee::anim_importer`); runtime file format
  (`archive.hpp`) with skeleton fingerprints. Tests with Khronos sample models.
- [x] **Step 5 — First sample.** `01_clip_player` (ByteGPU): skinned characters playing their clips, skeleton
  overlay colored by stiffness, ImGui timeline, model / clip switching, headless `--screenshot`.

## Phase 2 — Pose algebra
- [x] **Step 6 — Descriptions & programs.** `MotionBuilder` (rest, clip, blend, additive, masks, parameters);
  `compile` → `Program`; `ProgramState` per character; `blend_poses` / `add_pose_delta`. Sample: blend two clips.
- [x] **Step 7 — Blend spaces.** 1D / 2D blend spaces (gradient band interpolation) over parameters; samples with
  zero weight are skipped.
- [x] **Step 8 — Inertialization.** `Inertializer`: instant switches, decaying per-joint offsets (critically damped,
  frame-rate independent), stiffness included. Sample: smooth clip / blend switches.
- [x] **Step 9 — Contacts & phase sync.** Clip contacts and sync markers (archive v2), `find_feet` /
  `detect_contacts` / `annotate_contacts` (run by the importer), clip phase, synced blend spaces. Sample: synced
  blending, planted feet in green.

## Phase 3 — Control
- [x] **Step 10 — Character.** `Character`: `play` (inertialized), parameters, layers (blend / additive, masked),
  clip events (archive v3) and contact events, root motion; `ProgramState::clip_weights` / `joint_delta`. Sample
  runs on a Character with an event log. (State rules moved to later.)

## Refactor (between steps 10 and 11)
- [x] Code organization rules and glossary (`CLAUDE.md`); clips split into keys / annotations / builder with one
  validation module and private binary I/O (sampling ~20% faster); motions as a typed graph with a separate compiler;
  one program interpreter with lanes; `ProgramState` split (clip clocks, blend space weights); strong ids; internals
  out of public headers; sample split by responsibility. Behaviour unchanged: renders byte-identical, file format
  byte-identical.

## Phase 4 — Goals
- [x] **Step 11 — Goals.** `ik.hpp` (two-bone with pole and end rotation, look-at with limits), `goals.hpp`
  (`Goal` variant, `Goals` set, foot placement on ground queries with pelvis adjustment, slope alignment and
  smoothing), Character goals; contiguous skeleton subtrees (`subtree_end`, O(1) `is_ancestor`). Sample: look-at.

## Phase 5 — Physics
- [x] **Step 12 — Ragdoll.** `bytee::anim_physics` (Jolt v5.6.0, private): `PhysicsWorld`, `make_ragdoll_desc`
  (capsules from the skeleton, swing-twist limits, mass by volume), `Ragdoll` (pose in / pose out, impulses). Sample:
  Ragdoll button.
- [x] **Step 13 — Stiffness motors.** `Ragdoll::drive(target, placement)`: joint motors toward the animated pose,
  stiffness → spring frequency, the root anchored to the world by six motors (all solved by Jolt with the joints);
  `JointLimits` (`SwingTwistLimits` / `HingeLimits`), hinge knees and elbows found from limb chains; blend back with
  `blend_poses` by stiffness. Sample: Stiffness slider drives the motors, `--stiffness` (its Hold root / Blend back
  options were folded into the Reactions mode in step 14).
- [x] **Step 14 — Reactions.** `Reactions` (physics module) owns a ragdoll: Animated (motors hold the animation,
  blended back by stiffness), hits dip stiffness around the joint and recover, hard hits knock down; Falling (root
  released, muscle tone), Lying (settled; `facing()` up / down), GettingUp (placement moved under the body, lying
  pose blended into the animation). Ragdoll `mass`, `max_speed`, `part_joint`. Sample: Reactions mode (Hit, Knock
  down, Get up).

## Phase 6 — BytePhysics (approved 2026-11-26: D3, no mode wrapping a game's own Jolt)
- [x] **Step M1 — Physics on BytePhysics.** `anim_physics` on BytePhysics' API: `PhysicalCharacter::create(physics::World&,
  ...)` with a layer; its body an articulation (`articulation()`, `part_joint()`); `PhysicsBackend`, `JoltWorld`,
  `JoltBackend` and `anim_physics_jolt` removed; logic tests on `bytee::physics_scripted`, Jolt tests and benchmarks on
  `bytee::physics_jolt`; samples on BytePhysics with `FixedStepper` (Ball Toss without raw Jolt). One step because
  removing the backend breaks every user at once; the old M2 (tests) and M4 (docs) are part of it.
- [x] **Step M2 — Exact hits.** Ball Toss: contact events name the part a ball struck; the hit goes to that part's
  joint (`PhysicalCharacter::part_joint`), not the joint nearest the contact point.
- [x] **Step M3 — Characters on controllers.** Ball Toss: the thrower and the foxes move with BytePhysics character
  controllers (walls, steps, ramps) instead of the sample's 2D `keep_clear`, on a layer that touches only the level
  and other controllers (ragdolls and balls ignore it; the ragdolls' legs still kick balls); the level gains a ramp and steps; foot placement goals raycast the level under the feet.

## Phase 7 — Usable on its own
- [x] **Step 15 — Fetched dependencies.** ByteMath, BytePhysics and ByteGPU fetched (pinned commit, SHA-256) when there
  is no sibling directory; README with a complete example.
- [x] **Step 16 — Relocatable.** No absolute paths in samples and tests; `cmake --fresh` is enough after moving the
  directory; samples off by default without the Vulkan SDK's shader compiler.
- [x] **Step 17 — Samples on BytePlatform.** Windows, input, the frame clock and what feeds Dear ImGui come from
  BytePlatform instead of the window helpers compiled from ByteGPU's `samples/common`.
- [x] **Step 18 — Samples on ByteRender.** Its `Frame` takes the place of our own scene pass and shaders.

## Later
- State rules (conditional transitions), root rotation extraction
- Secondary motion (springs), retargeting (humanoid profile), LOD, recording / replay, motion matching
- Clip compression, SIMD pose blending, zero-weight pruning for plain blends
- Sample: base color textures (image decoding)
- FBX import (e.g. ufbx) for Mixamo assets; command-line converter (glTF → runtime files)
- Data-driven descriptions (files), editor tooling
- Shared-library builds, packaging (`install()` + `find_package(ByteAnimation)`)

## Open decisions
- (none)
