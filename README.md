# godot_mujoco

MuJoCo as a physics co-solver for Godot 4: robots and mechanisms are MuJoCo models, simulated by MuJoCo
next to Godot's own physics engine. The design is in [docs/SPEC.md](docs/SPEC.md), and decisions taken while
implementing it are in [docs/DECISIONS.md](docs/DECISIONS.md).

**Status: milestone M1 (core) is complete.** Models import from MJCF and URDF and simulate inside a
`World3D`, with visuals, handles and attachments. Composition, overrides, controllers, shared geometry, proxies,
mirrors and adoption are later milestones (SPEC §13).

## Pinned dependencies

| Dependency | Version | Notes |
|---|---|---|
| Godot | 4.7 (tested with 4.7.1) | |
| godot-cpp | 10.0.0-stable | built with `GODOTCPP_API_VERSION=4.7` |
| MuJoCo | 4.0.1 | official Linux x86_64 release, shipped in `addons/godot_mujoco/bin/` |
| MuJoCo Menagerie | commit `eea4c74` | test models only (Franka Panda, Unitree Go2) |

## Build from a clean checkout (Linux x86_64)

Requirements: CMake ≥ 3.17, a C++17 compiler, git, curl. Python 3 with numpy is needed only for the
reference comparison test.

```sh
thirdparty/fetch.sh                              # godot-cpp, MuJoCo and the test models, at pinned versions
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target godot_mujoco -j8    # -> addons/godot_mujoco/bin/
```

The build writes `libgodot_mujoco.linux.template_debug.x86_64.so`, and copies `libmujoco.so.4.0.1` and
MuJoCo's licence next to it. `addons/godot_mujoco/` is the addon as users install it: copy or link it
into a project's `addons/` folder. The importers register themselves; there is no plugin to enable.

## Run the tests

```sh
python3 -m venv --without-pip --system-site-packages .venv      # or a normal venv with numpy
.venv/bin/python -m pip install mujoco-core==4.0.1                 # official bindings, for the reference run
GODOT=/path/to/Godot_v4.7.1-stable_linux.x86_64 tests/run_all.py
```

The runner sets up both projects (models, two import passes), runs every M1 acceptance test and prints a
pass/fail table with the measured values. It needs a display for the rendering check (`DISPLAY=:0` by
default); pass `--skip-render` to skip that check. Single tests can be run by hand:

```sh
cd tests/project
$GODOT --headless --path . --import            # twice on a fresh checkout (the first pass loads the extension)
$GODOT --headless --path . --fixed-fps 60 res://main.tscn -- --test=pendulum
```

| Test | Checks |
|---|---|
| `pendulum` | period within 0.5% of the analytic value |
| `compare` + `tests/reference.py` | Panda and Go2 joint trajectories under the same controls match the official MuJoCo bindings within 1e-6 rad over 5 s |
| `import_models`, `render_models` | the Menagerie models and the Collada URDF import, build visuals, simulate and render |
| `api` | handles and instance methods: contacts, sensors, forces, teleport, reset, state kept across a runtime recompile, invalid handles after removal |
| `tick_order` | MuJoCo steps before Godot's physics server in the same tick, with the separate physics thread off and on |
| `time_scale` | at `Engine.time_scale = 0.5`, MuJoCo time is exactly half of physics time over 60 s |
| editor (`addons/mujoco_editor_test`) | SPEC §9.3 in the real editor: compiles, never steps, read-only handles, debounced recompiles, nothing generated saved |
| export | the demo exported as a `.pck` runs next to the engine binary with no source model files |

## Demo

`demo/` is a Godot project with a Panda (waving), a Go2 (standing under a PD controller) and a Collada URDF
arm. Run `tests/setup_models.sh demo` to link the Menagerie models into it, import it twice
(`$GODOT --headless --path demo --import`), then open or run it.

## Using it

```gdscript
var arm := MujocoModel3D.new()
arm.model = load("res://robots/panda/scene.mjcf")   # imported MujocoModel
arm.keyframe = "home"
add_child(arm)
arm.actuator("actuator1").control = 0.5             # applied in the next tick
print(arm.joint("joint1").position, arm.body("hand").global_transform)
```

- **Model files** are imported:
  - `.mjcf`, and `.xml` when the Project Setting `physics/mujoco/import_xml` is on;
  - `.urdf`, with `package://` paths resolved against `physics/mujoco/package_roots` or the import option.

  The imported resource holds the MJCF and every file it needs, so exported games don't need the sources.
  Meshes MuJoCo can't read (Collada, glTF) must be inside the project. They're converted with Godot's importers.
- **Units and frames:** the MuJoCo world is Godot's world frame (Y up). Z-up models are rotated by
  `up_axis` (default `Z`).
- **Settings** are under `physics/mujoco/` in Project Settings. The timestep defaults to 0.002 s, independent
  of the tick rate. The world steps in each physics tick, before user scripts and before Godot's physics
  server.

## Known limitations (M1)

- `visuals = SERVER` falls back to `NODES`. Height fields aren't drawn.
- `concave_collision = DECOMPOSE` falls back to `HULL`.
- Textures defined by six separate cube-face files (`cubefiles`) aren't supported (DECISIONS.md D14).
- `MujocoWorld` has no settings properties, `MANUAL` stepping or state save and load yet (M2).
- Linux x86_64 only.

## Licences

MuJoCo is Apache-2.0. Its licence and third-party notices ship in `addons/godot_mujoco/bin/`. Menagerie
models keep their own licences (copied next to each model by `tests/setup_models.sh`).
