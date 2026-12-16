# godot-mujoco

![The godot-mujoco showcase](docs/img/showcase_overview.png)

**MuJoCo robots in Godot 4.** godot-mujoco embeds the [MuJoCo](https://mujoco.org) physics engine as a GDExtension.
Robots and mechanisms are MuJoCo models, simulated with MuJoCo's accuracy; the rest of the scene stays ordinary Godot
physics (Jolt), and the two interact.

- **Robots are nodes.** Import MJCF or URDF files (MuJoCo Menagerie works as is), drop a `MujocoModel3D` into a
  scene, pose it in the inspector, script it.
- **Two engines, one scene.** Robots stand on Godot floors (triangle meshes included), Godot bodies hit robots with
  their real masses, raycasts see robots, and grippers pick up Godot objects.
- **Control at any rate.** Set actuator targets from `_physics_process`, or write a 500 Hz `MujocoController` in
  GDScript, with Jacobians, mass matrix and inverse dynamics available.
- **Godot tooling.** Attachments, weld nodes, contact signals in the Node dock, debug draw, mouse dragging, debugger
  monitors and a full class reference in the editor's help.

## Requirements

Godot 4.7 on Linux (x86_64, arm64), Windows (x86_64) or macOS (universal, 11+). MuJoCo 4.0.1 ships with the addon.

## Install

Download `godot-mujoco-<version>.zip` from the [releases](https://github.com/Ozuba/godot-mujoco/releases) (or the
latest CI run), copy its `addons/godot_mujoco/` into your project and restart the editor (model files import from
the second scan on).
To build it yourself:

```sh
thirdparty/fetch.sh   # pinned godot-cpp, MuJoCo for this platform, and test models
tools/build.sh        # writes the libraries into addons/godot_mujoco/bin/
```

## Quick start

```gdscript
var arm := MujocoModel3D.new()
arm.model = load("res://robots/panda/scene.xml")    # an imported MJCF or URDF file
arm.keyframe = "home"
add_child(arm)

arm.actuator("actuator1").control = 0.5             # a position servo's target
print(arm.body("hand").global_transform.origin)     # Godot world coordinates
```

## Documentation

The documentation, with tutorials and the class reference, is in [`docs/`](docs/) (Sphinx: `cd docs && make html`).
Every class is also documented in the editor's built-in help.

The [`demo/`](demo/) project is a showcase with one station per feature: grasping Godot objects, Godot balls hitting
a quadruped, robots on triangle-mesh terrain, welds triggered by contact signals, a 500 Hz balancing controller,
cloth and a soft body (flex) on a height field, and a mocap crane with rope and pulley tendons.

## Status

Young. CI builds every platform; the full test suite runs on Linux x86_64 and a smoke subset (simulation, import,
threading, error recovery) on Linux arm64, Windows and macOS. See [known limitations](docs/concepts/limitations.rst).

## Licences

MuJoCo is Apache-2.0; its licence and notices ship in `addons/godot_mujoco/bin/`. MuJoCo Menagerie models keep their
own licences.
