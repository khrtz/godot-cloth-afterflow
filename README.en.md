# godot-secondary-motion

A C++ GDExtension for Godot 4.7 that simulates hair, skirts, capes and accessories as bone chains with XPBD.

[日本語](README.md) ・ English

![license MIT](https://img.shields.io/badge/license-MIT-1f5fd6?style=flat-square)
![Godot 4.7](https://img.shields.io/badge/Godot-4.7-478cbf?style=flat-square)
![C++17 GDExtension](https://img.shields.io/badge/C%2B%2B17-GDExtension-8a8f98?style=flat-square)

**Status: work in progress — phase 1** (bone chains; measurements and figures in progress)

---

## What it solves

It addresses, in the solver, the problems that remain when secondary motion is built with Godot's `SpringBoneSimulator3D`.

| Problem | Built-in | This addon |
| --- | --- | --- |
| Links between chains | None: a leg slips between two chains and the hem splits into points | Distance-range constraints to the neighbouring chain, same row (horizontal) and next row (diagonal) |
| Contact between chains | Only joints (points) collide | Chain segments and the horizontal links also collide with capsules |
| Frame rate | Damping is applied per update, so 30 and 60 fps swing differently | Fixed internal step (1/240 s by default), inputs interpolated per step |
| Teleport and reset | `reset()` takes effect one frame late | Snaps to the pose in the frame it is called (or the jump is detected) |
| Inertia | Choice of a centre only | Root motion split into a followed part and a felt (world) part, with speed caps on the felt part |
| Shape | Stiffness towards the rest pose | Back to the current animated pose (relative to the parent's current direction), angle limits, tether, backstop |

## Install

Godot 4.7 or later. Copy `addons/secondary_motion/` into your project's `addons/`. Prebuilt libraries are CI artifacts (Windows and Linux, x86_64). To build:

```bash
git clone --recursive https://github.com/khrtz/godot-secondary-motion
cd godot-secondary-motion
pip install scons
scons target=template_debug      # editor and debug runs
scons target=template_release    # exported games
```

## Minimal example

```gdscript
var sm := SecondaryMotion.new()          # SkeletonModifier3D
var skirt := SMGroup.new()
skirt.group_name = "skirt"
skirt.root_pattern = r"^skirt_c\d+_1$"   # chain roots
skirt.member_pattern = r"^skirt_c\d+_\d+$"
skirt.profile = SMProfile.new()          # stiffness, drag, radius, ... with root-to-tip curves
sm.groups = [skirt]

var thigh := SMCollider.new()
thigh.bone = "LeftUpLeg"
thigh.shape = SMCollider.SHAPE_CAPSULE
thigh.radius = 0.07
thigh.height = 0.5
thigh.offset = Transform3D(Basis(), Vector3(0, 0.22, 0))
sm.colliders = [thigh]

$Skeleton3D.add_child(sm)
```

## How it works (summary)

One step (1/240 s by default):

1. Split the root motion into a followed part and a felt part; carry the particles by the followed part (the felt part has speed caps)
2. Predict: add gravity, wind and external forces to the velocity, advance positions
3. Constraints: stretch → shape (back to the animated pose, angle limit) → neighbouring chains (horizontal, diagonal) → tether and backstop
4. Collisions: particles and edges against spheres, capsules (optionally tapered), boxes and planes; fast shapes are tested from the side the particle was on at the start of the step
5. Velocity: drag, friction on contact, particle speed cap

For each rendered frame, the last step's state is carried with the root to the frame time and turned into bone rotations (a swing towards the particles, and for ring and sheet groups a twist that follows the cloth surface).

## Next

- Phase 2: mesh cloth (a coarse proxy mesh so a skirt can lift, contact with a body SDF)
- Phase 3: animation layer (inertialization blends, procedural lag, limb IK)

## License

MIT ([LICENSE](LICENSE)).

| Used | For | License |
| --- | --- | --- |
| Godot Engine 4.7 | runtime, tests | MIT |
| godot-cpp 10.0.0 | C++ bindings (submodule) | MIT |
| doctest 2.4.12 | core unit tests | MIT |
