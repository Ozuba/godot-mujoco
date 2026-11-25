# godot_mujoco

MuJoCo as a physics co-solver for Godot 4: robots and mechanisms are MuJoCo models, simulated by MuJoCo
next to Godot's own physics engine. The design is in [docs/SPEC.md](docs/SPEC.md), and decisions taken while
implementing it are in [docs/DECISIONS.md](docs/DECISIONS.md).

**Status: all milestones of SPEC §13 (M1–M6) are complete.** Models import from MJCF and URDF, as resources or as
editable scenes, and simulate inside a `World3D`, with visuals, handles and attachments. They compose through the scene
tree, take per-instance overrides (also as inspector properties), can be built and edited in code, and run
per-substep controllers. World state can be saved and loaded. Static Godot geometry is shared into MuJoCo, MuJoCo
bodies appear in Godot's physics as kinematic proxies (raycasts return their handles; Jolt and Godot Physics bodies
bounce off them), moving Godot bodies appear in MuJoCo as mocap mirrors, and Godot rigid bodies inside a robot's
interaction volume are adopted by MuJoCo (so it can grasp them) and handed back with their momentum. Recompiles run
in the background, stepping can run on a worker thread, and `debug_draw` shows geoms, contacts and forces at runtime
and in the editor.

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
thirdparty/fetch.sh     # godot-cpp, MuJoCo and the test models, at pinned versions
tools/build.sh          # both libraries -> addons/godot_mujoco/bin/ (or: tools/build.sh debug|release)
```

The build writes `libgodot_mujoco.linux.template_debug.x86_64.so` (editor, debug exports; `build/`) and
`libgodot_mujoco.linux.template_release.x86_64.so` (release exports; `build-release/`), and copies
`libmujoco.so.4.0.1` and MuJoCo's licence next to them. Release exports need the release library.
`addons/godot_mujoco/` is the addon as users install it: copy or link it into a project's `addons/`
folder. The importers register themselves; there is no plugin to enable.

**Continuous integration:** `tools/ci.sh` fetches, builds both libraries, sets up the reference venv and
runs the suite (downloading the pinned Godot binary when `GODOT` isn't set, and using `xvfb-run` for the
render check without a display). `.github/workflows/ci.yml` runs it on every push.

## Run the tests

```sh
python3 -m venv --without-pip --system-site-packages .venv      # or a normal venv with numpy
.venv/bin/python -m pip install mujoco-core==4.0.1                 # official bindings, for the reference run
GODOT=/path/to/Godot_v4.7.1-stable_linux.x86_64 tests/run_all.py
```

The runner sets up both projects (models, two import passes), runs every acceptance test and prints a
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
| `compose` + `tests/reference.py --mode compose` | Panda arm + hand composed with a `MujocoAttachment3D` matches the hand-merged `panda.xml` |
| `controller` + `--mode controller` | a GDScript `MujocoController._substep` PD loop runs at 500 Hz and matches the same controller in MuJoCo (`mjcb_control`) |
| `state` | `save_state` / `load_state`, then replaying the same controls, is bit identical; states from other worlds are rejected |
| `m2_api` | runtime override (zero recompiles), override properties, model built in code == MJCF, `MANUAL` stepping, `options_source`, space gravity, pause, contact signals |
| `static_drop`, `m3_api` | a MuJoCo box rests on a decomposed concave level shared from Godot; every shape type maps; moving/adding shared bodies recompiles |
| `raycast`, `ball_bounce` | Godot raycasts hit the moving arm and return `MujocoBody` handles; a Jolt ball bounces off the arm (separate thread off and on) |
| `mirror_door`, `mirror_wall`, `mirror_contacts` | an `AnimatableBody3D` door pushes a MuJoCo box; a MuJoCo car is blocked by a `CharacterBody3D`; mirrors never touch shared geometry or each other |
| `tick_order` | MuJoCo steps before Godot's physics server in the same tick, with the separate physics thread off and on |
| `time_scale` | at `Engine.time_scale = 0.5`, MuJoCo time is exactly half of physics time over 60 s |
| editor (`addons/mujoco_editor_test`) | SPEC §9.3 in the real editor: compiles, never steps, read-only handles, debounced recompiles, pose properties, inspector, scene import, decomposition (import option, tool, undo), nothing generated saved |
| `recompile_hitch`, `mirror_pool` | a runtime recompile happens on a worker without a frame hitch; spawned Godot bodies take pool spares without recompiling |
| `adopt_grasp`, `adopt_exact` | the arm grasps and lifts an adopted Jolt box and releases it to Godot with its momentum; an `"exact"` tool recompiles once |
| `perf`, `threaded` | the §11.1 performance targets; threaded stepping equals unthreaded stepping one tick later, bit for bit |
| `coupling` | a Godot ball hits a free MuJoCo box in zero gravity: momentum conserved over mass ratios 1:2 to 1:100, threaded too, no energy created |
| `momentum` | linear and angular momentum through coupling and adoption (spinning L-shaped body, off-centre hit), threaded too |
| `static_mujoco` | Godot bodies land on, and raycasts hit, geoms on an MJCF's worldbody |
| `restitution` | Godot's `bounce` in contacts MuJoCo resolves, both directions, against Godot's own result |
| `isolation` | a model MuJoCo rejects is left out with its error; the rest of the world keeps running |
| `scale` | 10 robots and 300 Godot balls: tick time and stability, threaded and not |
| `dynamics` | Jacobians vs finite differences, mass matrix and inverse dynamics, computed-torque tracking, Jacobian IK, MJCF and world welds |
| `perturb` | `MujocoPerturber`: Ctrl + drag holds a MuJoCo box at the cursor, pulls an arm link, lifts a Godot box; debugger monitors |
| `decompose_import` | a box dropped into a U-shaped mesh rests inside it with `concave_collision = DECOMPOSE` (on the hull without) |
| export | the demo exported as a `.pck` runs next to the engine binary with no source model files |

## Demo

`demo/` is a Godot project. Run `tests/setup_models.sh demo` to link the Menagerie models into it, import it twice
(`$GODOT --headless --path demo --import`), then open or run it.

- **`interaction.tscn`** (the main scene) is a showcase of six stations, each demonstrating one part of the
  integration, with a guide line at the bottom of the screen and keys 1–6 (0: overview) to visit them:
  1. **Turnstile (mirrors):** a Godot `AnimatableBody3D` sweeps MuJoCo crates around a Godot pen.
  2. **Pick and place (adoption):** the Panda picks Godot boxes off a pedestal and drops them into a Godot bin;
     MuJoCo simulates each box while it's held.
  3. **Ball rain (reaction coupling):** Godot balls hit a Go2 holding its stance; both react with their real masses.
  4. **Trimesh terrain:** the MuJoCo humanoid ragdolls down a staircase and a bumpy valley built as one Godot
     triangle mesh (`stations/terrain_station.gd`).
  5. **Weld & IK:** a Panda reaches a crate with Jacobian IK, and the `contact_started` signal of a fingertip
     `MujocoAttachment3D`, connected in the scene, switches on a `MujocoWeld3D` to carry it (`stations/weld_station.gd`).
  6. **Controller:** a `MujocoController` balances a cart-pole with LQR at 500 Hz through regular shoves
     (`stations/balancer.gd`).

  Hovering shows what a Godot raycast reports under the cursor (MuJoCo bodies appear as `MujocoBody` handles through
  their proxies). Left click throws balls, Ctrl + left drag grabs any robot link, crate or ball (a `MujocoPerturber`
  node), right drag orbits, the wheel zooms, F1 toggles debug draw (collision geoms, contacts, forces, adopted
  bodies), P pauses. The stations are nodes in the scene, editable in the editor.
- **`main.tscn`**: the Panda waves, the Go2 stands under a PD controller, and a Collada URDF arm swings.

## Using it

Every class is documented in the editor's help (F1, or Ctrl+click a class name in the script editor). The sources are
`doc_classes/*.xml`; after changing the API, regenerate them with
`cd tests/project && $GODOT --headless --path . --doctool ../.. --gdextension-docs` (existing text is kept) and fill in
what `tools/check_docs.py` reports.

```gdscript
var arm := MujocoModel3D.new()
arm.model = load("res://robots/panda/scene.mjcf")   # imported MujocoModel
arm.keyframe = "home"
add_child(arm)
arm.actuator("actuator1").control = 0.5             # applied in the next tick
print(arm.joint("joint1").position, arm.body("hand").global_transform)
arm.set("joint/joint1/damping", 2.0)                # override: written to MuJoCo, no recompile
```

Composition: put a `MujocoAttachment3D` (body or site) under an instance and another `MujocoModel3D` under it; the
child model is merged into the parent at the attachment. Per-substep control: add a `MujocoController` child with a
`_substep(model, dt)` method. Models can also be built in code:

```gdscript
var m := MujocoModel.new()
var pole := m.get_world_body().add_body("pole")
pole.pos = Vector3(0, 0, 1)
var hinge := pole.add_joint("hinge")
hinge.type = 3   # mjJNT_HINGE
var rod := pole.add_geom("rod")
rod.fromto = PackedFloat64Array([0, 0, 0, 0, 0, -0.5])
rod.size = PackedFloat64Array([0.02, 0, 0])   # packed arrays keep double precision
```

- **Model files** are imported:
  - `.mjcf`, and `.xml` when the Project Setting `physics/mujoco/import_xml` is on;
  - `.urdf`, with `package://` paths resolved against `physics/mujoco/package_roots` or the import option.

  The imported resource holds the MJCF and every file it needs, so exported games don't need the sources.
  Meshes MuJoCo can't read (Collada, glTF) must be inside the project. They're converted with Godot's importers.
- **Units and frames:** the MuJoCo world is Godot's world frame (Y up). Z-up models are rotated by
  `up_axis` (default `Z`).
- **Godot bodies hitting robots:** with `MujocoWorld.coupling = Reaction` (the default), a Godot `RigidBody3D` near a
  robot is simulated against it by MuJoCo with its real mass, and the reaction comes back to Godot as an impulse:
  momentum is conserved across the two engines (a 0.1 kg ball no longer launches a 10 kg crate). `Kinematic` keeps
  the older behaviour, where each engine treats the other's body as infinitely heavy. Each coupling spare costs about
  10 µs per tick; `coupling_pool` sets how many there are.
- **Kinematics and dynamics** (in the instance's dofs, Godot's world frame; also inside a `MujocoController`):
  `body.get_jacobian(point)` / `site.get_jacobian()` (linear and angular, 3 × n), `get_mass_matrix()`,
  `get_bias_forces()`, `inverse_dynamics(qacc)`, `set_generalized_forces(tau)`, `get_center_of_mass()`. Enough for
  operational-space control, Jacobian IK and computed-torque control in GDScript.
- **Equality constraints:** `instance.equality("name")` for a model's welds and connects (`active`, `data`), and
  `world.add_weld(body_a, body_b)` / `add_connect` between bodies of different instances (one recompile). In
  scenes, a `MujocoWeld3D` node does the same: point `node_a` / `node_b` at attachments or instances and toggle
  `active` (for example to hold a grasped object).
- **Contacts in the Node dock:** `MujocoAttachment3D.contact_monitor = true` emits `contact_started(other)` /
  `contact_ended(other)` for the body it follows.
  `activate()` holds the bodies where they are, for grasping or latching.
- **Mouse dragging:** add a `MujocoPerturber` node; at runtime Ctrl + left drag pulls any MuJoCo body or Godot
  rigid body toward the cursor with a damped spring (as in MuJoCo's viewer), and the wheel moves the drag plane.
- **Debugger monitors:** Debugger → Monitors → MuJoCo shows tick, step and sync time, contacts, instances,
  mirrors, proxies, adopted bodies, recompiles and solver iterations.
- **Editable visuals:** in the Import dock, "Import As: MuJoCo Model as Scene" turns a model file into a scene
  (a `MujocoModel3D` root with one `MujocoAttachment3D` per body holding real `MeshInstance3D` nodes), edited like an
  inherited glTF scene.
- **Concave collision meshes:** Godot trimeshes (`ConcavePolygonShape3D`) on static and kinematic bodies are represented
  exactly, as convex prisms behind their faces (flat neighbours merged); a very detailed trimesh can become thousands
  of MuJoCo pieces, which costs step time (warned). In MuJoCo models, a collision mesh is its convex hull. The import option
  `concave_collision = Decompose` splits concave collision meshes into convex pieces; for Godot scenes (glTF, ...) the
  advanced option `mujoco/decompose_concave_collision` does the same, and Project → Tools → "MuJoCo: Decompose
  Concave Collision Shapes" does it to selected nodes (undoable).
- **Settings** are under `physics/mujoco/` in Project Settings. The timestep defaults to 0.002 s, independent
  of the tick rate. The world steps in each physics tick, before user scripts and before Godot's physics
  server.

## Known limitations

- `visuals = SERVER` falls back to `NODES`. Height fields aren't drawn as visuals.
- Joint limit arcs aren't drawn; the `debug_draw` flags stand in for editor gizmos (DECISIONS.md D41).
- Mesh vertex and face data of a spec element can be set but not read back (no C accessor; DECISIONS.md D22).
- MuJoCo → Godot momentum at release is exact to ~1e-8, limited by Godot's single-precision body velocities.
- MuJoCo contacts cap restitution at about 0.68 (Godot `bounce` above that is capped, with a warning): less damped
  MuJoCo contacts become unstable.
- Godot integrates rotation without gyroscopic terms, so a tumbling asymmetric Godot body doesn't conserve angular
  momentum even alone (~1e-3 per second); coupled bodies inherit that.
- Reaction coupling covers Godot `RigidBody3D`s touching MuJoCo bodies; kinematic Godot bodies (`AnimatableBody3D`,
  `CharacterBody3D`) push MuJoCo bodies as infinitely heavy mirrors, as they do in Godot. Contacts between a Godot
  body and an adopted body are resolved by Godot only.
- Linux x86_64 only.

## Licences

MuJoCo is Apache-2.0. Its licence and third-party notices ship in `addons/godot_mujoco/bin/`. Menagerie
models keep their own licences (copied next to each model by `tests/setup_models.sh`).
