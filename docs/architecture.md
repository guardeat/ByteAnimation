# ByteAnimation — Architecture

## 1. Goals
- **One language for animation and physics.** A pose is not only where each joint should be, but also **how hard it
  holds that position** (stiffness). Clips author it, blends combine it, and the physics layer reads it as motor
  strength. Switching between "animated" and "ragdoll" is turning stiffness up or down, not swapping systems.
- **Easy to use.** Poses compose like math (`blend(idle, walk, run).by(speed)`, `base + aim.masked(upper_body)`);
  `play(clip)` needs no transition setup; IK is a goal (`feet_on(ground)`), not a node graph.
- **Professional.** Compressed clips, blend spaces, additive layers, masks, inertialization, automatic phase sync,
  root motion, events, retargeting, goals, powered ragdoll, hit reactions, getting up; later motion matching.
- **Fast and scalable.** Shared immutable data, small per-character state, structure-of-arrays poses, no allocation
  while evaluating, characters independent of each other (parallel by construction).
- **Standalone core.** Only ByteMath and the standard library; physics (Jolt), importing (cgltf) and rendering
  (ByteRender) live in separate modules.

## 2. Modules and layout
```
bytee::math (ByteMath, sibling directory)
   ↑
bytee::anim            core: skeleton, pose, clips, pose algebra, character, goals       (step 1+)
   ↑
bytee::anim_physics    physical characters, any engine: PhysicsBackend, PhysicalCharacter (steps 12-14, R4)
   ↑
bytee::anim_physics_jolt  Jolt behind PhysicsBackend: JoltWorld, JoltBackend (Jolt, private)
bytee::anim_importer   glTF → skeleton, skins, clips (cgltf, private)                     (step 4)
                       (both depend on the core only; neither on the other)
samples/               ByteRender samples (01_clip_player, 02_fox_hunt; shared samples/common) (step 5, R7)
```
```
include/bytee/anim/          public API (one concept per header)
  anim.hpp              umbrella header
  config.hpp            BYTEE_ANIM_ASSERT and build switches
  error.hpp             ErrorCode, Error, Result<T>, make_error
  ids.hpp               strong ids: ParamId, MaskId, GoalId, LayerId (Id<Tag_>: one tag type per kind, so other
                        modules add their own; default-constructed = invalid)
  skeleton.hpp          Skeleton (immutable joint hierarchy), SkeletonBuilder, JointIndex
  pose.hpp              Pose (local transforms + stiffness, SoA), local → model, blend_poses, add_pose_delta
  key.hpp               Key<T>, TranslationKey / RotationKey / ScaleKey / StiffnessKey, Interpolation
  clip.hpp              Clip (keyframe channels, sampling, annotations, phase)
  clip_annotations.hpp  Contact, ClipEvent, ClipAnnotations (a clip's contacts, sync markers, events)
  clip_builder.hpp      ClipBuilder, KeySpan
  contacts.hpp          find_feet, detect_contacts, annotate_contacts
  motion.hpp            MotionBuilder, Motion, Weight, ClipOptions, BlendSample(2D), blend / additive
  program.hpp           Program (compiled motion, move-only), ProgramState (per character), JointDelta
  inertializer.hpp      Inertializer: instant switches with decaying offsets
  ik.hpp                two-bone and look-at solvers, find_two_bone_chain, rest_local_axis, translate_in_model
  goals.hpp             Goal (two-bone, look-at, foot placement), Goals set, GroundQuery
  character.hpp         Character: play, layers, events, root motion
  archive.hpp           runtime file format: save / load skeletons and clips, file helpers
  detail/               internal types public classes need by value (clip channels)
importer/
  include/bytee/anim/gltf.hpp   import_gltf → GltfAsset { skeleton, skins, clips }
physics/
  include/bytee/anim/physics_backend.hpp PhysicsBackend: what a physics engine provides (per ragdoll, spans)
  include/bytee/anim/physical_character.hpp  PhysicalCharacter: hits, falling, lying, getting up
  include/bytee/anim/ragdoll.hpp         RagdollDesc / make_ragdoll_desc / validate_ragdoll_desc
  include/bytee/anim/detail/ragdoll.hpp  internal: one character's ragdoll in a backend (pose <-> bodies)
physics_jolt/
  include/bytee/anim/jolt_world.hpp      JoltWorld: a Jolt world of its own (PhysicsBackend)
  include/bytee/anim/jolt_backend.hpp    JoltBackend: ragdolls in a game's own Jolt system (PhysicsBackend)
  src/jolt_ragdolls.hpp                  the ragdolls of one Jolt system (build, drive, read, place)
src/                    implementations, plus private headers:
  validation.hpp        every data rule for clips and skeletons (ClipBuilder, Clip annotations, the archive)
  binary_io.hpp         bounds-checked little-endian reader / writer for the archive
  motion_graph.hpp      MotionBuilder's typed nodes (std::variant), parameter and mask records
  compiler.hpp          motion graph → ProgramData
  program_data.hpp      a Program's instructions and tables
  program_interpreter.hpp + program_lanes.hpp   the one instruction loop and its lanes
  program_state_data.hpp + clip_clocks.hpp + slot_range.hpp   what a ProgramState holds behind its pointer
  wrap.hpp              wrapping a looping quantity (clip time, phase, cycle) into its period
  blend_space_weights.hpp                        gradient band weights
tests/                  doctest unit tests and death tests
benchmarks/             micro-benchmarks
```

## 3. Core concepts
| Concept | What | Shared or per character |
|---|---|---|
| `Skeleton` | Joint names, parents (parents first), rest pose | shared, immutable |
| `Pose` | Local transform + stiffness per joint (SoA) | per character, reused buffer |
| `Clip` | Compressed keyframes per joint, stiffness curves, contacts, events, root motion | shared, immutable |
| Motion (pose expression) | Description of how poses combine: clips, blends, layers, masks | built by user code |
| `Program` | A motion compiled into flat instructions | shared, immutable |
| `Character` | Program instance state (times, weights, inertialization), poses, goals | per character |

Flow of a frame: **program → local pose → goals → physics → model pose → skinning matrices**.

## 4. Skeleton
- Built with a `SkeletonBuilder` from joint descriptions (`{name, parent name, rest transform}`) in any order;
  `build()` validates and returns `Result<Skeleton>`.
  - Errors (`ErrorCode::InvalidData`): empty or duplicate names, unknown parent, cycles, more than `k_max_joints`.
  - Joints are sorted **parents first** (depth-first, siblings in insertion order). `parent(i) < i` for every
    non-root joint, so local → model is one forward pass.
  - Several roots are allowed (props, IK targets that live outside the main hierarchy).
- `JointIndex` is `std::uint16_t`; `k_no_parent` (0xFFFF) marks roots; `k_max_joints` = 65535. `k_no_parent` is a
  reserved index rather than `std::optional`, because `parents()` is read once per joint in local → model.
- Storage (SoA): parents, names, rest pose (local transforms), plus a name index sorted by name for
  allocation-free `find_joint(std::string_view)`.
- Queries: `joint_count()`, `parent(i)`, `name(i)`, `find_joint(name)` → `std::optional<JointIndex>`, `rest_pose()`,
  `parents()`, `is_root(joint)`, `is_ancestor(ancestor, joint)`, `subtree_end(joint)`. Depth-first order makes every subtree the
  contiguous range `[joint, subtree_end(joint))`: subtree updates are one loop and `is_ancestor` is O(1).
- Immutable and movable; copyable (explicit sharing by reference is the norm, copies are allowed for tools).
- `SkeletonBuilder::build` validates everything a skeleton holds, once: names, parents, cycles and rest transforms
  (finite, non-zero rotation; rotations are stored normalized), so anything it builds saves and loads back.
- `fingerprint()`: FNV-1a hash of the joint names and parents (not the rest pose). Clips record the fingerprint of
  their skeleton. **One rule** decides whether a clip or program belongs to a skeleton: `Clip::is_for(skeleton)`
  (fingerprint and joint count) and `Program::is_for(skeleton)`. Functions returning `Result` report a mismatch as
  an error (`InvalidArgument`; `InvalidData` when loading a clip); functions without one assert.

## 5. Pose
- `Pose(skeleton)` allocates one entry per joint and starts at the rest pose with stiffness 1. After that it never
  allocates.
- Four arrays: `translations()`, `rotations()`, `scales()`, `stiffness()` (spans, mutable and const), plus
  `local(i)` / `set_local(i, transform)` for convenience.
- **Stiffness** ∈ [0, 1] per joint:
  - 1 — the joint holds the animated pose fully (default; without physics, stiffness has no visible effect).
  - 0 — limp: physics alone decides (ragdoll).
  - In between — a spring toward the animated pose; the physics module maps it to motor strength.
- Local → model: `to_model(skeleton, pose, std::span<math::Transform> model)` and
  `to_model_matrices(skeleton, pose, std::span<math::Mat4> model)` (the latter for skinning), one forward pass
  thanks to the parents-first order. Output spans are caller-owned (no allocation).
- `reset_to_rest(skeleton)` restores the rest pose and stiffness 1.

## 6. Clips
- Built with a `ClipBuilder{skeleton, name}` from keyframe tracks by joint name; `build()` returns `Result<Clip>`.
  The clip is bound to that skeleton's joint order (retargeting comes later).
  - Tracks: `translation`, `rotation`, `scale`, `stiffness` (`Key<T> { time, value }`), each `Interpolation::Linear`
    (rotations: `nlerp`, shortest path) or `Interpolation::Step`. Each track method takes a `KeySpan<T>`: a braced
    list (`{{0.0f, q}}`) or any contiguous range of keys (vector, array, span).
  - Duration: explicit (`duration(seconds)`, must cover every key) or the time of the last key.
  - Errors (`InvalidData`): unknown joints, duplicate tracks, empty tracks, negative / non-increasing key times,
    keys after the duration, non-finite values, zero quaternions, stiffness outside [0, 1]. A negative duration is
    `InvalidArgument`. Rotations are normalized.
- Storage: per channel, structure-of-arrays (`detail::Channel`: per-joint offsets, times, values, interpolation) —
  the only parallel arrays in clips, because sampling walks them every frame. **Every joint has every channel**: a channel without keys stores one key with the rest value (stiffness:
  `k_default_stiffness`), so `sample()` writes a complete pose in one uniform loop.
- `sample(time, pose, wrap)`: `Wrap::Loop` maps any time into [0, duration), `Wrap::Clamp` into [0, duration].
  Before the first key a channel holds the first value, after the last key the last value (also when looping —
  looping clips repeat their first key at the end, as glTF exports do). Keys are found by a branchless binary
  search, one channel at a time; no allocation.
- A clip's annotations (`ClipAnnotations { contacts, sync_markers, events }`) are separate from its keys:
  `annotations()`, `with_annotations(...)` (a validated, sorted copy); `with_contacts` / `with_events` replace one
  part and keep the rest.
- Contacts and sync markers: see §8.
- Later: cubic-spline keys (glTF `CUBICSPLINE`), compression (quantized rotations, shared constant channels),
  sampling cursors for sequential playback, event / root-motion tracks.

## 6b. Runtime format and import
- **Runtime format** (core, `archive.hpp`): `save(skeleton)` / `save(clip)` → bytes; `load_skeleton(bytes)`,
  `load_clip(bytes, skeleton)`; `read_file` / `write_file`. Little-endian, magic + version (`k_archive_version` = 3;
  version 2 added contacts and sync markers, version 3 events; older clips still load, without them). Keys are
  validated by the same rules as `ClipBuilder` (`src/validation.hpp`), so errors name the channel, key and joint
  (`corrupt clip data: rotation key 3 of joint 'arm' is a zero quaternion`).
  Loading treats the bytes as untrusted: sizes are checked before allocating, every invariant `sample()` relies on is
  validated (offsets, key order, finite values, ranges), skeletons are rebuilt through `SkeletonBuilder`, and the
  skeleton fingerprint must match. Corrupt data is `InvalidData`, never undefined behavior.
- **glTF import** (`bytee::anim_importer`, cgltf linked privately): `import_gltf(path)` → `GltfAsset { skeleton,
  skins, clips }`.
  - Skeleton: every skin joint plus all their ancestor nodes (e.g. `Armature` above the root joint), so clips keep
    glTF's local-transform meaning exactly; without skins, every node. Matrix nodes are decomposed.
  - Names: node names; empty → `node_<i>`; a taken name gets `_<i>` appended until unique (`a`, `a_2`, `a` →
    `a`, `a_2`, `a_2_2`). Unnamed animations → `animation_<i>`.
  - Skins: skin joint → skeleton joint mapping (the order mesh `JOINTS_0` indexes) and inverse bind matrices.
  - Clips: one per animation, annotated with contacts and sync markers (`annotate_contacts`) unless
    `GltfImportOptions::detect_contacts` is off. Weights (morph) channels and channels on nodes outside the skeleton are ignored;
    `STEP` stays step; `CUBICSPLINE` keeps the values and drops the tangents (linear); keys repeating the previous
    time replace it.
  - Errors name the file (and the animation): unreadable files and buffers, invalid glTF (cgltf validation),
    channels whose accessors do not match their path, and keys `ClipBuilder` rejects. Tests use small generated
    files (`tests/support/gltf_files.hpp`) besides the Khronos models.
  - FBX (e.g. Mixamo) is not supported; convert to glTF.

## 7. Pose algebra
- **Describe** with a `MotionBuilder{skeleton}` (code-first; a visual editor is optional, never required):
  ```cpp
  anim::MotionBuilder m{skeleton};
  const anim::ParamId speed = m.param("speed");
  const anim::Motion move = blend(m.clip(walk), m.clip(run), speed);                    // 0: walk, 1: run
  const anim::Motion body = blend(move, m.clip(wave), 1.0f, m.subtree_mask("spine"));    // upper-body layer
  anim::Result<anim::Program> program = m.compile(additive(body, m.clip(lean), 0.5f));
  ```
  - Nodes: `rest()`, `clip(clip, {speed, wrap, start_time})`, `blend(a, b, weight, mask?)`,
    `additive(base, layer, [reference = rest], weight, mask?)`. Free functions `blend` / `additive` read like math.
  - `blend_space(param, {{position, motion}, ...})` (1D) and `blend_space(x, y, {{{x, y}, motion}, ...})` (2D):
    samples at parameter values in any range (e.g. m/s, direction). Weights by **gradient band interpolation**
    (Johansen 2009, cartesian): `w_i = min_j saturate(1 - (p - p_i)·(p_j - p_i) / |p_j - p_i|²)`, normalized. No
    triangulation, any layout (grids included), smooth; a sample plays alone at its position; 1D reduces to linear
    interpolation between neighbors, clamped at the ends. Distinct finite positions, at most `k_max_blend_samples`
    (64) per space.
  - `Weight`: a constant in [0, 1] or a `ParamId` (a named float, clamped to [0, 1] when used as a weight) — a
    `std::variant`; `constant()` and `param()` are empty for the other kind.
  - `MaskId`: per-joint weights; `subtree_mask(joint, weight)` or explicit weights (validated by the same rule as
    Character layer masks).
  - Clip slots and blend spaces are positional indices (`std::size_t`, enumerated by `clip_count()` /
    `blend_space_count()`), like `JointIndex`: nothing hands out slot ids, so a strong id would only wrap a count.
  - A `Motion` is a handle (builder + node index); mixing motions of two builders asserts. The builder records the
    first mistake (unknown mask joint, foreign clip, duplicate parameter, weight outside [0, 1]) and `compile()`
    returns it as `InvalidArgument`.
- **Compile** → `Program`: `MotionBuilder` records a motion graph of typed nodes (rest, clip, blend, additive,
  blend space — a `std::variant`) and a separate compiler (`src/compiler.cpp`) emits typed post-order instructions
  (`RestOp`, `ClipOp`, `BlendOp`, `AdditiveOp`, `BlendSpaceBeginOp`, `SkipIfZeroOp`, `BlendSpaceOp`) over a stack,
  plus records for clip slots, blend spaces (samples with a position and, when synced, their clip slot), masks
  (weights and largest weight) and parameters (`{name, initial}`). All of it lives in private headers behind the
  move-only `Program`. Clip
  slots (one per clip node use), masks, parameter names and defaults, and the maximum stack depth. Compilation is
  iterative (deep motions cannot overflow the call stack). Immutable; shared by any number of characters. The
  skeleton and clips must outlive it.
  - Blend spaces compute their weights first (`BlendSpaceBegin`), and each sample's code is preceded by a
    `SkipIfZero` that jumps over it when its weight is zero (its stack entry is reserved but not written). A 2D space
    with 9 samples therefore samples only the 2–4 clips that matter. Clip times still advance for every clip, so a
    skipped clip stays in step when it comes back.
- **One interpreter** runs the instructions with a *lane* that gives them meaning: poses (`evaluate`), one joint's
  movement (`joint_delta`) and clip slot weights (`clip_weights`). A new node type is one instruction plus one
  function per lane. A blend space blends its first two weighted samples straight into the result (no pose copy).
- **Run** with a `ProgramState{program}` per character (behind one pointer, private to the library: parameters,
  `ClipClocks` for clip times, advances and synced cycles, one preallocated stack per lane; copyable, deep): clip times and parameter values, plus `stack_depth` poses
  allocated once. `set(param | name, value)`, `update(seconds)` advances every clip by its speed and wraps it,
  `evaluate(pose)` runs the instructions without allocating, `set_clip_time`, `reset`, `blend_space_weights`
  (for tools: the current weights of a blend space).
- **Pose operations** (`pose.hpp`), also usable directly:
  - `blend_poses(a, b, w, mask, out)`: lerp translation / scale / stiffness, nlerp rotation, per-joint weight
    `w * mask[j]`.
  - `add_pose_delta(base, layer, reference, w, mask, out)`: rotation `base * nlerp(identity, reference⁻¹ * layer,
    w)`, translation `base + (layer - reference) * w`, scale `base * lerp(1, layer / reference, w)`, stiffness
    `saturate(base + (layer - reference) * w)`.
  - **Stiffness rules**: blends interpolate it, additive layers add their difference (clamped), masks select it per
    joint — so stiffness authored in clips survives every combination.
- Later: pruning of zero-weight branches of plain blends, shared clip times for reused clip nodes, data-loaded descriptions.

## 8. Transitions and synchronization
### Inertialization (step 8)
- `Inertializer{skeleton}` switches motions instantly and fades the difference (D. Bollo, "Inertialization", GDC
  2016; critically damped form from D. Holden, "Spring-It-On", 2021):
  ```cpp
  state.evaluate(pose);                        // whatever plays now
  if (switched) inertia.transition(pose, 0.1f); // halflife in seconds
  inertia.update(pose, dt);                    // pose becomes the output
  ```
- At `transition`, per joint: offset = (last output extrapolated one frame with its velocity) − new pose, velocity =
  the last output's velocity (the new motion's velocity is unknown; the offset carries the old momentum).
  Translation, rotation (rotation vector, `output = exp(offset) * target`), scale and stiffness (clamped to [0, 1]).
- `update`: decays every offset exactly (`x(t) = (x0 + (v0 + y x0) t) e^(-y t)`, `y = 2 ln 2 / halflife`, so any
  frame rate gives the same curve), except right after a transition, then adds it to the pose and records the output
  (two pose buffers, swapped; no allocation). Per joint, one record of channel offsets and velocities.
- No crossfade: the old motion is never evaluated after the switch. A transition during a transition starts from the
  actual output, so it is seamless. `reset()` after teleports; `is_active()`.
- The Character API (step 10) uses it for `play()`.

### Contacts and phase sync (step 9)
- **Contacts** (`Contact { joint, start, end }`, wrapping when `start > end`) and **sync markers** (sorted times in
  [0, duration), e.g. each time the leading foot lands) are part of a clip: `contacts()`, `sync_markers()`,
  `in_contact(joint, time)`, and `with_contacts(contacts, markers)` (a validated copy).
- **Detection** (`contacts.hpp`), from the clip's own motion in model space, relative to each joint's motion and the
  character's size (a fox in centimeters, a human in meters, no tuning):
  - `find_feet(skeleton, clip, FootOptions)`: non-root joints carrying at most `max_subtree_fraction` (a tenth) of
    the skeleton whose lowest point is within `ground_tolerance` (15%) of the character's height of the lowest such
    joint (a fox's front legs end at the wrist); of a grounded chain the joint highest up is kept.
    `ContactOptions::feet` passes the options through `annotate_contacts`.
  - `detect_contacts`: in contact below `min + 0.25 × (vertical range)` of the joint over the clip, debounced.
    Height only: most game clips are animated in place, where a planted foot slides backwards at walking speed.
    Runs over the loop seam merge into one wrapping contact.
  - `annotate_contacts`: feet + contacts + sync markers from the first foot that lands. The importer runs it on every
    clip (`GltfImportOptions::detect_contacts`, default on).
- **Phase**: with k markers, `phase_at(time)` ∈ [0, k): segment i runs from marker i to marker i + 1 (the last wraps
  to the first of the next loop); without markers it is the normalized time. `time_at_phase`, `segment_duration`.
- **Synced blend spaces** (`blend_space(..., {.sync = true})`): the clips that are direct samples share one cycle
  position u ∈ [0, 1). `update` advances it at the weight-blended rate `Σ wᵢ · speedᵢ / (segment durationᵢ · kᵢ)`
  (cycles per second; a walk/run blend gets a cycle length in between) and places every clip at
  `time_at_phase(u · kᵢ)`, so feet land together. Synced clips loop; their start time and wrap are ignored.
  `cycle` / `set_cycle` (position in the cycle, [0, 1)) for tools. Every use of a blend space gets its own entry (weights, sync state).

## 8b. Character (step 10)
- `Character{skeleton, {root_motion_joint, extract_root_motion, halflife, event_weight_threshold}}`: one animated
  character. It owns only per-character state (a `ProgramState`, layer states, an `Inertializer`, poses, events);
  programs and clips are shared and must outlive it while played.
- `play(program)` / `play(clip)` (compiled once per clip and kept): starts from the beginning; the jump from the
  current pose fades with the halflife (inertialization, §8). `set(name, value)` reaches the program and every layer.
- Layers: `add_layer(name, program, {weight, mask, additive})` in order over the base motion — blended toward
  (`blend_poses`) or added relative to the rest pose (`add_pose_delta`); `LayerId` strong ids, `find_layer(name)`,
  `set_layer_weight`, `layer_state`. Masks and weights are validated (same mask rule as `MotionBuilder::mask`).
- Characters move (cached clip programs and layer states live on the heap), so they can be kept in a vector; they do
  not copy.
- `update(seconds)`: clocks (scaled by `set_playback_rate`; fades run in real time), pose, layers, root motion
  extraction, fade, events. No allocation (`play` / `add_layer` may allocate).
- **Events** (`events()`, at most `Character::k_max_events` = 64 per update): `CharacterEvent { what, clip,
  weight }` where `what` is a `std::variant<ClipEventCrossed{name}, ContactBegan{joint}, ContactEnded{joint}>`: clip
  events (`ClipEvent { name, time }`, authored with
  `ClipBuilder::event`, archive v3) and contact begin / end crossed during the update, forwards, backwards and over
  loop seams. They come from clips whose effective weight (`ProgramState::clip_weights`: blends split, masked blends
  and additive layers keep the base) exceeds the threshold, or from the heaviest clip when none does — no double
  footsteps in a 50/50 blend.
- **Root motion** (`root_motion()`): `ProgramState::joint_delta(joint)` runs the program for that single joint, each
  clip contributing its movement between its previous and current time (`clip_advance`, loops unwrapped), weighted
  like the pose. With `extract_root_motion` the joint's horizontal translation is reset to its rest value in the
  pose: the game moves the character. The rotation delta is reported, not extracted.
- Later: state rules (transitions on conditions), root rotation extraction.

## 9. Goals (IK)
- **Solvers** (`ik.hpp`): stateless, in model space, allocation-free. They read the pose's model transforms and update
  the pose and those transforms for every changed joint and its subtree (one loop over the contiguous range), so
  solvers chain. Stiffness is left as it is.
  - `solve_two_bone(skeleton, pose, model, chain, {target, pole, weight, keep_end_rotation, end_rotation_offset})`:
    the goal (lerped by weight from the end's position) is clamped to the chain's reach; the law of cosines places the
    mid joint in the plane of the goal and the pole (default: the mid joint's current side; a straight chain bends
    toward any perpendicular); the root and mid turn with `from_to`; the end keeps its model rotation (a foot stays
    flat), optionally turned by an offset (slope alignment). `find_two_bone_chain(skeleton, end)`.
  - `solve_look_at(..., joint, {target, forward, max_angle, weight})`: turns the joint's local forward axis to the
    target, limited and weighted. `rest_local_axis(skeleton, joint, model_direction)` gives the forward axis from the
    character's facing direction.
  - `translate_in_model`: moves a joint in model space (the pelvis, for foot placement).
- **Goals** (`goals.hpp`): `Goal = std::variant<TwoBoneGoal, LookAtGoal, FootPlacementGoal>`, built by name
  (`two_bone_goal`, `look_at_goal(skeleton, joint, facing)`, `foot_placement_goal(skeleton, pelvis, {feet}, ground)`).
  A `Goals` set solves them in order and keeps what goals need between frames (each kind with its own state);
  `GoalId` strong ids. A goal's setup (chain, joint, pelvis, legs) is fixed when added; its per-frame settings are
  reached by kind — `two_bone(id)` → `TwoBoneTarget&`, `look_at(id)` → `LookAtTarget&`, `foot_placement(id)` →
  `FootPlacementSettings&` (asking for another kind asserts) — and `set_enabled`.
- **Foot placement**: a `GroundQuery` (`std::function<std::optional<GroundHit>(Vec3)>`, height and normal under a
  model-space point) is asked under each animated foot. Feet move up or down by the ground height (the animation's
  ground is y = 0), smoothed with a halflife; the pelvis follows the lowest foot (so every leg reaches, at most
  `max_pelvis_drop`); each leg is solved with two-bone IK keeping the foot's rotation, turned to the ground normal.
  Knees bend the way the animation bends them, or toward `knee_direction` when a leg is straight.
- **Character**: `goals()` is its `Goals` set; goals run last in `update` (after the fade), so targets are reached
  exactly.
- Later: whole-body / multi-joint chains (FABRIK / CCD), look-at distributed over spine and neck, hand-on-object
  with orientation targets.

## 10. Physics (`bytee::anim_physics`, `bytee::anim_physics_jolt`)
Two layers — a translation layer between animation and physics engines:
- **`bytee::anim_physics`** depends on the core only. Users program against animation concepts: a
  **`PhysicalCharacter`** (a body holding its animation with stiffness; hits, falls, lies, gets up) built from a
  ragdoll description, simulated by a **`PhysicsBackend`**.
- **`PhysicsBackend`** (`physics_backend.hpp`) is what an engine provides, per ragdoll, in world meters:
  `create_ragdoll(RagdollBuild{bodies, motors})` → `RagdollHandle` (strong id), `destroy_ragdoll`, `drive(handle,
  span<BodyDrive>)` (each body's target — the root's world transform, the others' rotation relative to their parent —
  and stiffness), `read(handle, span<Transform>)`, `teleport`, `add_impulse`, `max_speed`, `is_asleep`. The backend
  never steps: whoever owns the world does, between a character's `update` and `read_pose`. **Documented exception
  to "no virtual dispatch on hot paths"**: a character makes two virtual calls per frame (`drive`, `read`), each
  carrying the whole ragdoll — at the frame boundary, never inside sampling, blending or solving.
- **`bytee::anim_physics_jolt`** implements the backend with Jolt Physics (v5.6.0, FetchContent, SHA-256 pinned),
  linked privately: no Jolt type appears in its headers; `physics_jolt/src/jolt.hpp` holds the includes, collision
  layers and conversions. Built without its tools, GPU compute, debug renderer, profiler or floating-point exception
  traps; on macOS its archive is created without ar's symbol table step so empty object files do not warn.
- A game with another engine (or its own world) implements `PhysicsBackend` itself; tests use a scripted fake.

- **`JoltWorld{gravity, time_step, max_bodies}`** (meters; a time step that is not positive asserts): a Jolt system of
  its own with a single-threaded job system (the simulation runs on the calling thread; deterministic for the same
  inputs; no internal threads), `add_ground` / `add_box` (`Result`: `CapacityExceeded` when the world is full),
  `step(seconds)` in fixed steps (at most 8 per call; a long hitch drops time, keeping at most one step owed). Its
  ragdolls live in `detail::JoltRagdolls` (one per Jolt system: a slot list of Jolt ragdolls with their motors;
  building them from `RagdollBuild`s). A world outlives its characters.
- **Jolt's process-wide registry** (allocator hooks, type factory) is the module's single exception to "no global
  state": a reference-counted lease (`detail::JoltRuntime`) held by every `JoltWorld` (never by a `JoltBackend`);
  users never see it. Jolt's
  trace messages go to stderr, so the zero-noise checks catch them.
- **`JoltBackend{system, {object_layer}}`** (`jolt_backend.hpp`, R4e): characters in a Jolt `PhysicsSystem` the
  **game** owns, so they live in the game's existing world. The game owns everything Jolt: initialization and shutdown
  (`RegisterDefaultAllocator`, `Factory::sInstance`, `RegisterTypes`, the trace hook), the system and its broad-phase
  / object layers and filters, its scenery, and stepping (`PhysicsSystem::Update`, between characters' `update` and
  `read_pose`). The backend takes **no `JoltRuntime` lease** and never touches Jolt's allocator, factory or trace; so
  a game that initializes Jolt itself must not also use a `JoltWorld` in the same process (its lease would initialize
  and release Jolt's registry under the game). Ragdoll bodies are dynamic bodies on the given `object_layer` (the
  game's layer for moving bodies; the game's filters decide what they hit); the desc holds it as `std::uint32_t`
  because Jolt's `ObjectLayer` is 16 or 32 bits (`JPH_OBJECT_LAYER_BITS`): a value that does not fit, or Jolt's
  invalid layer, asserts. The public header forward-declares `JPH::PhysicsSystem` instead of including Jolt — valid
  because Jolt v5.6.0's namespace is the fixed `JPH` (no option renames it); the game's Jolt must be the same build
  as ours (`bytee_anim_fetch_jolt` reuses an existing `Jolt` target). Non-copyable, non-movable (characters refer to
  it); destroying it removes the ragdolls still there (bodies and root anchors) from the system. **Threading**: every
  call (create, drive, read, teleport, impulses, destroy) happens outside the game's `PhysicsSystem::Update`, one
  thread at a time.
- **Ragdolls in a shared system.** `detail::JoltRagdolls` works with any system and layer: it is given both, adds the
  root anchors (a six-axis constraint to `Body::sFixedToWorld`) to that system and removes them with the ragdoll.
  Each ragdoll's collision group id (which filters its parent / child pairs and must be unique in the system) is its
  root body's id, unique among live bodies, so any number of backends can share one system without a shared counter.
  A game whose own bodies use a `GroupFilterTable` with group ids of its own could clash with these ids; groups of
  other kinds are unaffected.
- **Single precision only.** Positions cross into Jolt as `Vec3` where Jolt takes `RVec3` (body and constraint
  positions in `jolt_ragdoll_build.cpp`, `RVec3::sZero()` in `teleport`, `Vec3(root)` when reading a pose in
  `jolt_ragdolls.cpp`); that is the same type only without `JPH_DOUBLE_PRECISION`, so `jolt.hpp` refuses a double
  precision Jolt at compile time. Supporting one needs those conversions done in `RVec3` and verified.
- **`make_ragdoll_desc(skeleton, {meters_per_unit, total_mass, min_bone_fraction, radius_fraction, swing_limit,
  twist_limit})`** → `RagdollDesc` (plain data, editable): the pelvis is the first joint with two or more children
  (root and armature nodes above it get no body); below it every bone of at least the minimum length becomes a capsule
  spanning exactly the bone from its joint to its main child — of the children far enough away to be bones, the one
  that best continues the bone coming in (the spine runs on to the neck, not to an arm; at the root, the largest
  subtree); end joints (head, hands, feet) right below a bone get a capsule continuing it; short bones (twist
  helpers, fingers) and leaves below them follow their parent part. Mass by capsule volume; swing-twist limits at
  every joint (twist about the bone).
- **`validate_ragdoll_desc(skeleton, desc)`** (one function, separate from building the bodies; creating a character
  runs it): one root part first, parents before children and up the skeleton, one part per joint, finite capsules with a
  radius, positive masses, limits in range, sensible settings — errors name the part and the problem.
- **`detail::Ragdoll`** (internal; move-only; destroys its backend ragdoll): the math between poses and bodies,
  backend-agnostic. Each body's transform *is* its joint's transform (the capsule is offset along the bone), so poses
  map both ways without extra frames. `set_pose(pose, placement)` teleports; `read_pose(pose, placement)` writes the
  simulated transforms of part joints into a pose and keeps the given (animated) local transforms of other joints;
  `drive(target, placement)`, `add_impulse(joint, impulse)`, `part_of(joint)`, `max_speed`, `is_asleep`. The
  placement puts model space in the world; the desc's `meters_per_unit` scales model units (0.01 for centimeter
  rigs).
- **Joint limits** are data: `RagdollPart::limits` is a `JointLimits` variant — `SwingTwistLimits{swing, twist_min,
  twist_max}` (a ball joint, twist about the bone) or `HingeLimits{axis, min, max}` (rotation about one axis in the
  joint's rest frame; 0 is the rest pose, positive bends). `make_ragdoll_desc` finds limbs — chains of parts that
  start at a branching part and end at a leaf, at least three parts long — and makes the joint between the limb's two
  longest consecutive bones (knee, elbow) a hinge. The bend direction comes from the rest pose when the limb is
  bent there; a straight limb bends toward `-forward` (legs: limbs starting at the pelvis) or `forward` (arms).
  Options: `hinges`, `hinge_bend`, `hinge_extension`, `forward`.
- **Stiffness motors** (`detail::Ragdoll::drive(target, placement)`, once per frame before the world steps): every part's joint motor
  pulls the part's rotation relative to its parent part toward the target pose's; the spring frequency is the joint's
  stiffness × `RagdollDesc::motors.frequency` (20 Hz, below Jolt's limit of half the step rate; critically damped by
  default, `motors.damping`), stiffness 0 turns the motor off. The root part has no joint above it: a six-axis
  constraint to the fixed world (`detail::RootAnchor`, framed at the root's transform at creation) carries motors
  of the same kind toward the root's target transform (1: held in place, sagging millimeters under the body's weight;
  0: free). Every drive is a Jolt constraint motor, so the solver resolves them together with the joints: root
  controllers applied from outside the solver (setting velocities or impulses once per frame) fought the joints and
  either sagged centimeters or oscillated, and were rejected. Motors are mass-normalized springs, so the same
  stiffness feels the same on any character.
- **Blending back** needs no new function: `blend_poses(simulated, animated, 1, animated.stiffness(), out)` shows
  each joint between its simulated and animated transform by its stiffness (hides motor lag where the pose is held,
  keeps the simulation where it is limp).
- **`PhysicalCharacter`** (`physical_character.hpp`, step 14 as `Reactions`, renamed in R4):
  `PhysicalCharacter::create(backend, skeleton, pose, placement, {body: RagdollOptions, reactions: ReactionOptions})`
  (or with an edited `RagdollDesc`) owns its ragdoll; the character's forward comes from the description. Each frame:
  `update(animated, seconds)` before the world steps, `read_pose(out)` after; `mass()`, `is_asleep()`,
  `hit_factor(joint)`. States (`ReactionState`):
  - **Animated** — the motors pull toward the animation (root held); the output is blended back by stiffness, so
    held joints show the animation and weakened ones the simulation.
  - `hit(joint, impulse)` pushes the part and dips stiffness around the joint: the hit joint drops to
    `hit_stiffness`, the dip shrinks by `hit_spread` per joint of distance (along the skeleton) and recovers
    linearly over `recovery_time` (a hit counts fully for the frame it lands). A hit changing the whole body's velocity
    by `knock_down_speed` (|impulse| / mass) or more knocks the character down instead; `fall()` does so directly.
    Falling and lying characters are only pushed; while getting up, a knock-down hit drops the character again and a
    lighter one is absorbed by the get-up blend.
  - **Falling** — the root is released, every joint keeps at most `fall_stiffness` (muscle tone); the output is the
    simulation. When the fastest part stays under `settle_speed` for `settle_time`, the character is **Lying**: every
    motor relaxes (so the bodies can sleep) and `facing()` (`Facing::Up` / `Down`, from the root's forward) tells
    which get-up clip to play.
  - **GettingUp** — `get_up()` (or `get_up_delay` seconds after lying down) moves the placement under the body (its
    horizontal position and heading, the height kept) and blends from the lying pose (limp) to the animation over
    `get_up_time` (smoothstep); the ragdoll follows the blended pose. Then Animated again.
  - `placement()` is where the character is (the user draws it there); `set_placement()` moves it while Animated.
  No allocation per frame; hits cost O(joints × depth).

## 11. Threading
- Shared data (`Skeleton`, clips, programs) is immutable: safe to read from any thread.
- A character is used by one thread at a time; characters never touch each other, so evaluating them in parallel
  needs no locks. The library has no global state and no internal threads; scheduling is the user's (a job system
  helper may come later).

## 12. Errors
- `Result<T>` = `std::expected<T, Error>`; `Error { ErrorCode code; std::string message; }`; `make_error(code,
  "format {}", args...)`. Codes: `InvalidArgument`, `InvalidData`, `Io`, `CapacityExceeded`.
- `BYTEE_ANIM_ASSERT(condition, "format {}", args...)` for programmer errors (index out of range, mismatched pose and
  skeleton sizes); on unless `NDEBUG`, or forced with `BYTEE_ANIM_ASSERTS` = `ON` / `OFF`.

## 13. Build and testing
- CMake static library `bytee::anim` (C++23), linking `bytee::math` publicly. ByteMath comes from
  `BYTEE_ANIM_BYTEMATH_DIR` (default: the sibling `../ByteMath`) unless a `bytee::math` target already exists.
- Presets `debug`, `release` (LTO), `asan` (ASan + UBSan), `tsan`.
- Options: `BYTEE_ANIM_ASSERTS`, `BYTEE_ANIM_WARNINGS_AS_ERRORS`, `BYTEE_ANIM_LTO`, `BYTEE_ANIM_BUILD_IMPORTER`,
  `BYTEE_ANIM_BUILD_PHYSICS`, `BYTEE_ANIM_BUILD_PHYSICS_JOLT`, `BYTEE_ANIM_BUILD_SAMPLES`, `BYTEE_ANIM_BUILD_TESTS`,
  `BYTEE_ANIM_BUILD_BENCHMARKS`, `BYTEE_ANIM_DOWNLOAD_ASSETS`, `BYTEE_ANIM_SANITIZE`, `BYTEE_ANIM_BYTEMATH_DIR`,
  `BYTEE_ANIM_BYTERENDER_DIR`.
- Jolt is compiled optimized in Debug too (D4): unoptimized, it dominated every debug physics test and sample frame.
  Our own code stays unoptimized there; sanitizers still cover Jolt's code.
- Offline builds: `BYTEE_ANIM_DOWNLOAD_ASSETS=OFF` skips the Khronos models (the importer tests on them are left out;
  the samples need them). The other dependencies are FetchContent downloads, which an offline build provides through
  `FETCHCONTENT_SOURCE_DIR_<NAME>`.
- doctest unit tests, one executable per module (`bytee_anim_core_tests`, `bytee_anim_importer_tests`,
  `bytee_anim_physics_logic_tests`, `bytee_anim_physics_tests`), each linking only its module, plus
  `bytee_anim_physics_jolt_backend_tests` (links Jolt itself to play a game owning its Jolt system: `JoltBackend` in it,
  and the `PhysicsBackend` contract checked directly on both `JoltWorld` and `JoltBackend`); one ctest entry per test
  file (doctest's source-file filter; an entry that selects no test fails). Every public function is exercised by a
  test that checks its result, errors by their documented `ErrorCode`. Shared helpers in `tests/support/`
  (`joint()` fails the test for an unknown name, `model_of`, `max_rotation_error`, test skeletons, random poses, small
  clips and compiling (`programs.hpp`), physics fixtures: fixed 60 Hz frames, `joint_in_world`, a reacting humanoid
  `ReactionScene`, a game's own Jolt system `GameWorld` (`jolt_game.hpp`)). Files a test writes go to the
  build directory. Property tests on random inputs use fixed seeds; golden runtime-format files of every version the
  loader accepts are in `tests/data/`. Death tests: one executable (`bytee_anim_death_tests`) runs the case named by its
  argument, one ctest entry per case; cases for library asserts run only where the library has asserts (single-config
  generators register them only then; multi-config generators register them and disable them per configuration).
- Zero-allocation tests (`tests/allocation/`): `bytee_anim_allocation_tests` (core) and
  `bytee_anim_physics_allocation_tests` (with `BYTEE_ANIM_BUILD_PHYSICS_JOLT`) replace every global `operator new` /
  `delete` overload with versions counting per thread (`AllocationCounter`, `allocations_of`) and forwarding to the C
  allocator. After a warm-up frame they check that `Character::update` (synced blend space, masked blend, masked layer,
  root motion, events, a goal, an inertialized switch), `ProgramState` (update, evaluate, clip weights, joint deltas),
  `Goals::apply` (two-bone, look-at, foot placement), the pose algebra and `Inertializer`, and `Ragdoll::drive` /
  `read_pose`, `PhysicalCharacter::update` / `read_pose` and `JoltWorld::step` allocate nothing. Jolt's own allocations go
  through its allocator hooks (malloc), which the count does not see. The replacement works under ASan and TSan too
  (the sanitizer runtimes intercept malloc / free below it); a test checks that every kind of `new` is counted, so a
  replacement that stopped taking effect would fail instead of passing silently.
- Threading test (`test_threads.cpp`, run under the `tsan` preset): 8 characters sharing one program (synced blend
  space, mask, layer) on 4 threads match single-threaded evaluation bit for bit (a hash of every frame's pose and root
  motion); several threads sample the same clips and skeleton at once. Shared test data comes from
  `tests/support/locomotion.hpp`.
- Importer tests use Khronos glTF sample models, downloaded at configure time into the build tree (never committed)
  from `KhronosGroup/glTF-Sample-Assets` at a pinned commit and verified by SHA-256: CesiumMan (CC-BY 4.0, Cesium),
  Fox (CC0 / CC-BY 4.0, PixelMannen / @tomkranis / @AsoboStudio / @scurest), RiggedSimple and RiggedFigure
  (CC-BY 4.0).
- Option `BYTEE_ANIM_BUILD_IMPORTER` (default on) builds the importer and fetches cgltf (pinned, SHA-256).
- Options `BYTEE_ANIM_BUILD_PHYSICS` (default on: the engine-independent physics module) and
  `BYTEE_ANIM_BUILD_PHYSICS_JOLT` (default on: the Jolt backend, fetches Jolt; samples need it); physics tests
  (`test_physics_world.cpp`, `test_ragdoll.cpp`, `test_ragdoll_motors.cpp`, `test_ragdoll_shapes.cpp`,
  `test_reaction_states.cpp`, `test_reactions.cpp`) form `bytee_anim_physics_tests` (white-box where they test the
  internal `detail::Ragdoll` against a `JoltWorld`; with `BYTEE_ANIM_BUILD_PHYSICS_JOLT`). PhysicalCharacter's
  reaction logic is tested without any engine in `bytee_anim_physics_logic_tests` (`test_physical_character.cpp`,
  `test_physical_character_falls.cpp`; links only `bytee::anim_physics`, built with `BYTEE_ANIM_BUILD_PHYSICS`): a
  scripted `FakeBackend` (`tests/support/fake_backend.hpp`) records every call per ragdoll (the bodies built, the last
  drive, teleports, impulses, destroys) and returns the state the test sets (body transforms, the fastest body's
  speed, sleep, a full world), so drive targets and stiffness are checked exactly frame by frame (1/8 s frames and
  binary-fraction options) — and a backend other than Jolt is shown to plug in.
- Benchmarks (`benchmarks/`, option `BYTEE_ANIM_BUILD_BENCHMARKS`): one executable, `bytee_anim_benchmarks`, one
  source file per module on a shared harness (`harness.hpp`: best of 5 runs, nanoseconds per unit of work; every
  benchmark returns a checksum of its outputs into a volatile sink, so no measured work can be optimized away) and
  shared data (`scene.hpp`: 10k characters on one random 100-joint skeleton, three 2 s clips). `bench_core.cpp`:
  sampling, programs, a 2D blend space, `Character::update`, IK goals, local → model. `bench_pose.cpp`: `blend_poses`
  and `add_pose_delta` with and without a mask, `Inertializer::update` after a transition. `bench_motion.cpp`: a
  synced 1D blend space (3 clips with sync markers), a `Character` with a masked layer. `bench_goals.cpp`: foot
  placement (2 legs). `bench_archive.cpp`: `load_clip`. `bench_physics.cpp` (with `BYTEE_ANIM_BUILD_PHYSICS_JOLT`):
  256 animated `PhysicalCharacter`s in one `JoltWorld`, per character and frame the cost of `update` + `read_pose`
  (the backend's two virtual calls, §10) and of `JoltWorld::step`, timed separately. Run for numbers with
  `cmake --build --preset release && build/release/bin/bytee_anim_benchmarks`; `--quick` (100 characters, 8 physical
  ones, one run) is registered in ctest as `bytee_anim_benchmarks.quick` (label `benchmark`; exclude with
  `ctest -LE benchmark`), judged by exit code. Output is the result lines only.
- Option `BYTEE_ANIM_BUILD_SAMPLES` (default on for top-level builds) builds the samples with ByteRender from
  `BYTEE_ANIM_BYTERENDER_DIR` (default: the sibling `../ByteRender`, added with `add_subdirectory`; needs Vulkan).
  The window and ImGui helpers are ByteRender's own sample helpers (`samples/common`), compiled from its tree;
  ByteRender itself is not modified and depends on neither ByteMath nor ByteAnimation.

## 14. Samples
- `samples/common` (`bytee_anim_sample_common`, headers under `<bytee/samples/...>` so they never clash with
  ByteRender's own `samples/common` headers): `App` (window, GPU, swapchain, ImGui, the scene and HUD passes, the
  render graph and the frame loop; a sample supplies `update` / `build_ui` / `submit` callbacks), `CommandLine` (declared
  options, flags and positional arguments; unknown options are errors; the common `--frames`, `--screenshot`,
  `--time`), GPU setup, ImGui session, character models (glTF meshes via cgltf), model facts (`joint_containing`,
  `estimate_facing`), skin matrices, `ScenePass` (ground, any number of skinned meshes — rigid props are one-joint
  skins — and lines; draw data copied per frame into buffers sized once), offscreen PPM screenshots. Shaders in
  `samples/common/shaders`. Cameras stay in their samples (each has one: orbit, follow).
- `02_fox_hunt [--frames N] | --screenshot out.ppm [--time s]`: a small third-person game. The hunter (CesiumMan)
  walks with WASD, aims with the mouse and holds a gun out along the aim (two-bone IK); foxes survey, wander and flee
  (their clips, inertialized switches); a shot fox drops as a ragdoll (a `PhysicalCharacter` in a `JoltWorld`, knocked down, limp so it sleeps).
  The HUD shows the score and the per-phase update cost; `--frames` runs an autopilot.
- `03_ball_toss [--frames N] | --screenshot out.ppm [--time s]`: character control with an independent upper body,
  and physical reactions. The thrower's legs play the walk clip facing the movement (walking backward when backing
  away from the aim; standing still, the feet turn only once the torso has twisted 70°); its upper body is a masked
  layer (the walk clip held still: no arm swing), look-at goals on the spine, chest and head turning the torso to the
  aim, and two-bone IK winding the right arm up and throwing (hold, release; a heavy ball on the right button; the
  arc is drawn while winding up). The sample owns its Jolt world, as a game would (`playground.cpp`: Jolt's registry,
  layers, ground, crates, balls) and puts every character in it through `JoltBackend`; a contact listener turns a
  ball striking a character's body into `PhysicalCharacter::hit` on the nearest joint (stagger, or fall, lie and get
  up), resting balls trip passing foxes, and "loose arms" (E) drops the arms' stiffness so they swing physically. The
  HUD toggles the layer, the torso aim and the loose arms to compare.
- `01_clip_player [model.glb] [--frames N]`: plays the clips of a skinned glTF character (default: the Khronos
  models). GPU linear blend skinning (vertices pulled by device address, joint matrices `model[joint] *
  inverse_bind[joint]` in a per-frame buffer), the skeleton drawn on top colored by stiffness, an ImGui panel with
  model / clip selection, a second clip blended on top (a synced 1D blend space in a `MotionBuilder` program, with a
  sync toggle to compare; the timeline scrubs the shared cycle), feet drawn green while in contact, an event log
  (feet landing), smooth (inertialized) switches with an adjustable half-life, a look-at goal (the head follows a
  target circling it; the model's facing is estimated from the head position for quadrupeds and the toes for bipeds),
  a Reactions mode (the character reacts in its own physics world: Hit, Knock down, Get up, its state shown; drawn at
  the reactions' placement; centimeter rigs get 0.01 m per unit, mass by size; `--ragdoll seconds` renders a
  screenshot that long after a knock-down, `--stiffness s` sets the motor strength)
  — all driven by an `anim::Character`,
  play / pause / loop / speed, a timeline to scrub, and a stiffness
  scale (the ragdoll's motor strength). Orbit camera. `Player` composes `ClipPlayback` (the program built from the
  chosen clips, the timeline), `LookAt`, `PhysicsMode` (its own `JoltWorld` + `PhysicalCharacter`), an `EventLog`
  and the skeleton lines.
  `--frames N` exits after N frames and also switches model and clip on the way (automated runs).
- `01_clip_player [model.glb] --screenshot out.ppm [--time t]`: no window; renders one frame offscreen and writes
  it (visual checks in automated runs).
- Layout: `main.cpp` (setup and the loop), `options` (command line, model discovery), `player` (an
  `anim::Character` plus what the scene and UI need), `player_ui`, `orbit_camera`, `screenshot`, `gpu` (instance and
  device), `character_model` (glTF mesh loading), `character_pass` (rendering).
- Meshes are read by the sample with cgltf (ByteAnimation does not load meshes). Textures are not decoded yet: a
  clay material with faceted normals from screen-space derivatives (works for meshes without normals, like the Fox).
