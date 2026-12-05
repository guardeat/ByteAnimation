# ByteAnimation

Character animation for the ByteEngine family in C++23 (namespace `bytee::anim`): skeletons, clips, a composable
pose algebra, smooth transitions, goals (IK) and physics-driven animation — every pose carries a per-joint
stiffness that drives a powered ragdoll. The core depends only on [ByteMath](../ByteMath); the physics module on
[BytePhysics](../BytePhysics).

```sh
cmake --preset release && cmake --build --preset release
./build/release/bin/01_clip_player          # CesiumMan, Fox, ... with a timeline (needs ../ByteRender and Vulkan)
```

- Rules: [`CLAUDE.md`](CLAUDE.md)
- Design: [`docs/architecture.md`](docs/architecture.md)
- Plan: [`docs/roadmap.md`](docs/roadmap.md)

## License
MIT — see [LICENSE](LICENSE).
