# godot-mujoco — MuJoCo as a physics co-solver for Godot

Status: M1–M5 implemented; see `docs/DECISIONS.md` for how each section was implemented.
Revision 5. Revision 2 made models resources wrapping an `mjSpec`, placed by instance nodes (§12 explains why).
Revision 3 added URDF mesh handling, substep controllers, state save and load, contact signals, fractional substeps, velocity extrapolation for mirrors, kinematic updates through the physics server, and defined editor behaviour.
Revision 4 settles the open questions (§14.1); most visibly, model files are now imported into self-contained resources, so they work in exported games (§5.1).
Revision 5 folds in what implementing M1 taught (§14.2): MuJoCo 4.0.1, overrides as dynamic properties, gravity from the World3D's physics space, pause handling, and the exact attach, naming and stepping rules.
Scope: a standalone Godot 4 addon. It has no dependency on ROS, rclgd or any sensor package.

## 1. Purpose

Godot's physics engines, Godot Physics and Jolt, model a robot as separate rigid bodies held together by joint constraints.
That works for games and wheeled robots. Long kinematic chains, stiff joint drives, large mass ratios and contact-rich manipulation drift and jitter.

MuJoCo solves articulated systems exactly, in generalized (joint) coordinates, with implicit actuators and a contact model built for robotics.

godot-mujoco runs MuJoCo next to Godot's physics engine:
- **MuJoCo simulates robots and mechanisms**, described by MuJoCo models (MJCF or URDF), and the objects they physically interact with.
- **Godot's physics engine simulates everything else**: props, crowds, vehicles, game logic.
- **The two exchange geometry and poses every physics tick**, and hand objects over to each other when a robot touches them.

### 1.1 Goals
1. **Godot's resource-and-instance pattern.** A MuJoCo model is a resource (like a `Mesh`), and a node places it in the world (like a `MeshInstance3D`). The model file stays the single source of truth.
2. **Full MuJoCo feature coverage.** Models are parsed and compiled by MuJoCo itself, so tendons, flex, plugins, keyframes and every other MJCF feature work without translation.
3. **Composition through the scene tree.** Robots are assembled by nesting model instances (a gripper on an arm), merged with `mjSpec` attachment.
4. **Shared geometry.** The static world authored for Godot physics is reused by MuJoCo without duplicate authoring.
5. **Two-way interaction** with the active Godot physics engine through the public `PhysicsServer3D` API only, so it works with Godot Physics and Jolt.
6. **Deterministic, controllable stepping** that fits Godot's fixed physics tick and also supports manual stepping.
7. **Runtime parameter changes without recompiling** wherever MuJoCo allows it.

### 1.2 Non-goals
- **Replacing Godot's physics server** (`PhysicsServer3DExtension`). See §12.
- **Simulating `RigidBody3D` or `Joint3D` nodes as MuJoCo bodies**, except temporarily through adoption (§7.5).
- **Authoring robots body by body as Godot nodes.** Models come from files or from code (§5.6). A node-based authoring tool may come later; it would write into a `MujocoModel`.
- **Several independent MuJoCo simulations in one `World3D`.** Use separate `World3D`s (e.g. a `SubViewport` with `own_world_3d`) for separate simulations.
- **Middleware integration** (ROS or other). Other packages can build it on the public API.
- **GPU or batched simulation** (MJX, MuJoCo Warp, many parallel worlds). Possible later; the design must not prevent it (§11.2).

## 2. Terms

| Term | Meaning |
|---|---|
| **Model** | A `MujocoModel` resource: one `mjSpec`, loaded from MJCF or URDF or built in code. |
| **Instance** | A `MujocoModel3D` node placing a model in the scene. One model can have many instances. |
| **MuJoCo world** | The single compiled simulation of one `World3D`: every instance merged into one `mjModel` / `mjData`. |
| **MuJoCo-owned body** | A body of a MuJoCo model, or an adopted Godot body. Simulated by MuJoCo. |
| **Godot-owned body** | Any `PhysicsBody3D`, simulated by Godot's physics engine. |
| **Shared static geometry** | Static Godot colliders copied into the MuJoCo world as fixed geoms. |
| **Mirror** | A MuJoCo mocap body tracking a moving Godot-owned body, so MuJoCo bodies collide with it. |
| **Proxy** | A kinematic body in Godot's physics server tracking a MuJoCo-owned body, so Godot bodies and queries collide with it. |
| **Adoption** | Temporarily handing a Godot `RigidBody3D` to MuJoCo, inside an interaction volume (§7.5). |
| **Tick / substep** | One Godot physics frame / one `mj_step`. A tick runs an integer number of substeps. |

## 3. Architecture

Godot's own patterns, mapped onto MuJoCo:

| Godot pattern | godot-mujoco |
|---|---|
| `Mesh` resource + `MeshInstance3D` node | `MujocoModel` resource (wraps an `mjSpec`) + `MujocoModel3D` node |
| `material_override` on an instance | `overrides` on the instance: parameter changes applied at compile time, the model file untouched |
| `BoneAttachment3D` | `MujocoAttachment3D`: follows a named body or site |
| Nested scenes | A `MujocoModel3D` under an attachment is merged into the parent model with `mjs_attach` |
| One physics space per `World3D`; settings in Project Settings; optional `WorldEnvironment` node | One MuJoCo world per `World3D`, created automatically; defaults in Project Settings under `physics/mujoco/`; an optional `MujocoWorld` node overrides them |
| `PhysicsDirectBodyState3D` accessors | Handles (`MujocoBody`, `MujocoJoint`, `MujocoActuator`, ...) returned by name from an instance |

```
Level (Node3D)
├── MujocoWorld                      optional: solver settings for this World3D
├── Floor, Walls (StaticBody3D)      → shared into the MuJoCo world automatically
├── Crate (RigidBody3D)              → Godot physics; adopted by MuJoCo near a robot
└── Arm (MujocoModel3D)              model = panda.mjcf, overrides = {"joint/joint1/damping": 2.0}
    ├── HandMount (MujocoAttachment3D, body = "hand")
    │   └── Gripper (MujocoModel3D)  model = robotiq.mjcf → attached to "hand" at compile, prefix "Arm/HandMount/Gripper/"
    └── WristMount (MujocoAttachment3D, site = "wrist_cam")
        └── Camera3D
```

```mermaid
flowchart LR
  subgraph Godot
    R[MujocoModel resources] --> I[MujocoModel3D instances + attachments]
    S[StaticBody3D / AnimatableBody3D / RigidBody3D]
  end
  subgraph MuJoCo world, one per World3D
    W[root mjSpec → mjModel / mjData]
  end
  subgraph Godot physics server
    P[Jolt or Godot Physics]
  end
  I -- mjs_attach + overrides --> W
  S -- shared static geoms, mirrors, adoption --> W
  W -- poses --> I
  W -- proxies --> P
  P -- poses of Godot bodies --> S
```

**Frames and units.** The MuJoCo world runs in Godot's world frame: Y up, meters, kilograms, seconds, radians, with gravity passed as a vector (Godot's project gravity by default). Models are usually Z-up; each instance rotates its model into Y-up when attaching it (`up_axis`, §5.2). Handles return poses in Godot's world frame.

## 4. Ownership and interaction rules

| | MuJoCo-owned | Godot `RigidBody3D` | Godot kinematic (`AnimatableBody3D`, `CharacterBody3D`) | Godot `StaticBody3D` |
|---|---|---|---|---|
| **MuJoCo-owned** | Full MuJoCo contacts | Inside an interaction volume: adopted, so full MuJoCo contacts. Outside: MuJoCo sees a mirror (infinite mass) | MuJoCo sees a mirror | MuJoCo sees shared static geoms |
| **Godot-owned** | Godot sees a proxy (kinematic, infinite mass) | Godot physics | Godot physics | Godot physics |

Consequences, to be stated in the user documentation:
- **Physically correct robot–object interaction happens inside interaction volumes**, where objects are adopted. Outside them, robots and Godot bodies only block each other.
- **Raycasts, shape queries, `Area3D` and Godot bodies see MuJoCo bodies through proxies**, with no user action.

## 5. API

All classes are registered by the GDExtension. Names are final unless marked *(tbd)*.

### 5.1 `MujocoModel` (extends `Resource`)
Wraps one `mjSpec`. Model files are **imported**, the way Godot imports glTF: the source file stays the source of truth, and the import produces a self-contained `MujocoModel` resource, so `load("res://robots/panda.mjcf")` returns a `MujocoModel` in the editor and in exported games.

| Importer | Recognizes | Notes |
|---|---|---|
| MJCF | `.mjcf`, and `.xml` files whose root element is `<mujoco>` (Project Setting `physics/mujoco/import_xml`, on by default). A `.xml` whose root is `<robot>` goes to the URDF reader; other XML files, and fragments that other models include and that aren't models themselves, are set to Godot's "skip" importer and stay plain files (D77). | `mj_parseXML`, with includes, meshes and textures resolved relative to the file, as MuJoCo does. |
| URDF | `.urdf` | MuJoCo's URDF reader. `package://` paths resolve against the import option `package_roots`, defaulting to the Project Setting `physics/mujoco/package_roots`, and otherwise by finding the package in the project: a folder above the file named like it, a folder of that name next to one, or a folder whose `package.xml` names it (D77). xacro must be expanded beforehand. Static links are kept as bodies by default (`fuse_static`), so every link name, e.g. `tool0` or `camera_link`, can be used by handles and attachments. |

Models are distributed as `.xml` (MuJoCo Menagerie, dm_control, robot vendors), so a downloaded folder is imported as it is: no renaming, no settings. Files that aren't models are left alone as described above. ASCII STL meshes are converted to binary (MuJoCo reads only binary STL), and file references that differ from the file names only in case are matched. Model files already in a project when the addon is installed are imported when the editor next starts (D77).

**What the imported resource contains:** the pre-processed MJCF text, plus every file it needs (meshes, textures, height fields, skins) as an in-memory file set that MuJoCo reads through its virtual file system (`mjVFS`). At runtime, nothing is read from the filesystem, so models work from a `.pck` in exported games.
The text is MuJoCo's own `mj_saveXMLString` output of the parsed model, compiled against the file set: includes are flattened, asset directories removed, and file references point into the file set. The resource is saved compressed, together with the Godot-side visuals and the import log.

**Import options** (Import dock, per file): `package_roots`, `concave_collision` (§5.1.1), `default_up_axis` (the initial `up_axis` of new instances), `visual_meshes` (import Godot-side visuals or not), `fuse_static` (URDF only, default off: MuJoCo's URDF reader fuses static links into their parents, which removes their names).

**First import:** the importers belong to the GDExtension, which Godot discovers during a project's first filesystem scan; model files are imported from the next scan on (editor restart, or a second `--import` in scripts).

#### 5.1.1 Mesh formats
MuJoCo reads only STL, OBJ and MSH mesh files, and its URDF reader discards `<visual>` elements by default. Many URDFs reference Collada (`.dae`) or glTF meshes. The importers pre-process mesh references before MuJoCo parses the file:
- **Collision meshes in an unsupported format** are converted with Godot's importers (at import time, in the editor) to vertex and face data, and stored in the file set as OBJ, so MuJoCo can read them. Godot's importers only work on files inside the project, so such meshes (and their `package_roots`) must be inside `res://`; STL, OBJ and MSH files can be anywhere.
- **`concave_collision`** decides what a concave collision mesh becomes:
  - `HULL` (default): one convex hull, which is how MuJoCo treats every collision mesh anyway, so the model behaves as it would in MuJoCo's own viewer;
  - `DECOMPOSE`: split into convex pieces with Godot's V-HACD (as in §9.2), each a separate geom on the same body.
- **Visual meshes in an unsupported format** (URDF `<visual>`, MJCF visual geoms) are removed from the MuJoCo spec and imported as Godot scenes, recorded on the model with their body and pose. Instances draw them with the rest of the model (§8). If static bodies are fused, the visual is recorded on the nearest ancestor body that keeps its identity.
- **URDF collision geoms** go to geom group 3 (MuJoCo puts them in group 0, `<visual>` geoms in group 1), the Menagerie convention, so the default `visual_groups` draw only the visuals. Groups don't affect physics.
- **The import log** lists every conversion and is shown in the inspector.

**Reimporting:** editing the main source file reimports it automatically, and live instances recompile (§6.5). Changes to included files and meshes don't trigger a reimport, because Godot's import system tracks one source file per import. They're picked up with a manual reimport: Godot's own "Reimport" button in the Import dock, or "Reimport model" in the `MujocoModel3D` inspector (§9.1). The import log lists every included file and mesh, so it's clear what a model depends on.

- **Saving:** "Save as MJCF" (§9.1) writes a model's spec to a new source file, which is then imported like any other. A URDF can be saved this way as MJCF; URDF itself is import-only.
- **Building in code:** `MujocoModel.new()` creates an in-memory model, at runtime or in the editor. Spec editing is in §5.6.

| Method | Notes |
|---|---|
| `from_string(xml: String) -> MujocoModel` (static) | Parse MJCF text. |
| `to_mjcf() -> String` | Serialize the spec. |
| `validate() -> String` | Compiles the model on its own; returns "" or MuJoCo's error. |
| `get_body_names()`, `get_joint_names()`, `get_actuator_names()`, `get_site_names()`, `get_sensor_names()`, `get_keyframe_names()` | For editors and scripts. |

### 5.2 `MujocoModel3D` (extends `Node3D`)
Places a model in its `World3D`'s MuJoCo world.

| Property | Type | Default | Notes |
|---|---|---|---|
| `model` | `MujocoModel` | null | |
| `up_axis` | enum | `Z` | The model's up axis (`Z`, `Y`). `Z` rotates the model so its +Z becomes Godot's +Y and its +X becomes Godot's -Z (forward). For a nested instance, only the difference to its parent's `up_axis` applies, because it's attached in the parent's body frame (§6.2). |
| `overrides` | Dictionary | `{}` | `"<kind>/<name>/<attribute>" → value`, MJCF attribute names, e.g. `"joint/joint1/damping": 2.0`, `"geom/pad/friction": Vector3(1, 0.005, 0.0001)`, `"body/link3/mass": 1.2`, `"actuator/grip/kp": 300.0`. Unknown keys produce a warning naming the key. This is the storage of the override properties below. |
| `keyframe` | String | "" | Initial state from one of this instance's own model keyframes. Nested instances choose theirs independently (§6.2). |
| `initial_joint_positions` | Dictionary | `{}` | Joint name → value, applied after `keyframe`. Storage of the `pose/` properties. |
| `initial_controls` | Dictionary | `{}` | Actuator name → control, applied after `keyframe`. Storage of the `control/` properties. |
| `visuals` | enum | `NODES` | `NODES`: draw the model's visual geoms as internal nodes (§8). `SERVER`: draw them straight through `RenderingServer`, for models with thousands of visual geoms. `NONE`: draw nothing (user meshes go on attachments). |
| `visual_groups` | int (flags) | groups 0–2 | MuJoCo geom groups drawn as visuals. Menagerie models keep collision geoms in group 3. |
| `collision_layer_override` / `collision_mask_override` | int | 0 | Non-zero replaces every geom's `contype` / `conaffinity` (§6.3). 0 keeps the model's values. |
| `interaction_radius` | float | 0.0 | Adoption volume around the model's bodies (§7.5). 0 disables adoption for this instance. |

**Pose and control properties.** `pose/<joint>` (hinge and slide joints, a slider within the joint's limits, degrees for hinges) and `control/<actuator>` (within the control range). In the editor they edit the initial state (`initial_joint_positions`, `initial_controls`), applied immediately without recompiling, so robots can be posed in the inspector. At runtime they read and write the live joint position (a teleport) and control. Both can be animated: animate `control/` to drive a robot physically, `pose/` to place it kinematically.

**Override properties.** Every override key is also a property of the instance, the way `ShaderMaterial` exposes `shader_parameter/<name>`: `arm.set("joint/joint1/damping", 2.0)`, `arm.get("joint/joint1/damping")`. The inspector lists the common numeric attributes of every element of the model, in sections by kind and element name, showing the model's value until overridden, with revert buttons and undo. AnimationPlayer can animate them. Setting one writes the `overrides` dictionary; reverting removes the key. Attributes without a property (structural or rarely used ones) are set through the dictionary or `set()`.

| Method | Notes |
|---|---|
| `body(name)`, `joint(name)`, `actuator(name)`, `site(name)`, `sensor(name)`, `geom(name)` | Handles (§5.4). Names are the model's own, without instance prefixes. The same name returns the same handle object. |
| `get_qpos() / set_qpos(PackedFloat64Array)`, `get_qvel() / set_qvel(...)`, `get_ctrl() / set_ctrl(...)`, `get_sensordata()` | This instance's slices of `mjData`, for fast bulk access. Each handle exposes its addresses (`qpos_address`, `dof_address`, ...) in these slices. |
| `reset(keyframe := "")` | Restore this instance's initial state. |
| `teleport(transform: Transform3D)` | Move the instance: free root bodies get the new pose and zero velocity; welded roots move with it. |
| `get_full_name(name) -> String` | Name in the compiled world, with the instance prefix (for `save_mjcf` output and debugging). |

**Placement rules:**
- **Welded models:** if the model's root bodies have no free joint, they are attached to the world at the instance's transform. Moving the instance node at runtime moves them by updating their `body_pos` / `body_quat`, without recompiling. This is a teleport: contacts don't see a base velocity. A robot on a moving platform should have the platform in MuJoCo (e.g. a slide joint driven by an actuator).
- **Free-floating models:** a root body with a free joint starts at the instance's transform. Later node transform changes don't affect it; use `teleport()`.
- **Nesting:** an instance whose nearest `MujocoModel3D` ancestor is reached through a `MujocoAttachment3D` is attached to that attachment's body or site, at its transform relative to the attachment (§6.2). An instance directly under another `MujocoModel3D`, without an attachment in between, is a compile error.

### 5.3 `MujocoAttachment3D` (extends `Node3D`)
Follows a body or site of its nearest `MujocoModel3D` ancestor, like `BoneAttachment3D` follows a bone.

| Property | Notes |
|---|---|
| `body` / `site` | The name to follow; exactly one must be set. |
| `offset` | Apply `offset_transform` (default true). |
| `offset_transform` | The attachment's pose relative to the body or site. Moving the attachment in the editor updates it; the node's own transform is driven, like `BoneAttachment3D`'s, and isn't the offset. |

- **Updates:** its global transform is set every tick, with physics interpolation for rendering.
- **Uses:** visual meshes, cameras, lights, gameplay nodes, and nested `MujocoModel3D`s (composition).
- **In the editor:** attachments snap to the body or site pose of the model's initial state, so scenes can be laid out without running.

### 5.4 Handles
Lightweight `RefCounted` objects returned by an instance, cached by kind and name so that one element has one handle object (which signals connect to). They stay valid across recompiles; their addresses are updated.

| Handle | Members |
|---|---|
| `MujocoBody` | `global_transform`, `linear_velocity`, `angular_velocity` (world frame; writable for free bodies; `global_transform` also for mocap bodies, `mocap` tells which), `get_acceleration()` (as an accelerometer reads it, gravity included), `apply_force(force, position)`, `apply_torque(torque)` (into `xfrc_applied` for the next tick), `get_contacts() -> Array[Dictionary]` (position, normal, force, other body handle or Godot node), `mass`, `inertia` |
| `MujocoJoint` | `position`, `velocity` (writable as teleport), `force` (read-only, the actuator force at the joint), `limits`, `type`, `qpos_address`, `dof_address`. Values by joint type: hinge and slide `float`; ball `Quaternion` position and `Vector3` velocity (local frame); free `Transform3D` position and `[linear, angular]` velocity and force (world frame). Addresses index the instance's own arrays (`get_qpos()`, ...), whose layout is the model's own, as when MuJoCo loads it alone. |
| `MujocoActuator` | `control` (the `ctrl` value applied in the next tick), `control_range`, `force` (read-only) |
| `MujocoTendon` | `length`, `velocity`, `limited`, `limits`, `actuator_force`, `limit_force` (read-only), `get_path()` (spatial tendons' path points) |
| `MujocoSite` | `global_transform` |
| `MujocoSensor` | `value: PackedFloat64Array` (from the model's `<sensor>` elements, updated every tick), `type` |
| `MujocoGeom` | `global_transform`, `size`, `friction` (writable), `collision_layer` / `collision_mask` (writable) |

Writable parameters (friction, damping, gains, mass, ...) are also available through `overrides` and take effect immediately at runtime (§6.5).

**Common to all handles:**
- `is_valid() -> bool`: false after a recompile removed the element (e.g. its instance was freed). Using an invalid handle is an error, not a crash.
- **Threads:** handles may be used on the main thread and the physics thread; other threads must not use them.

**Contact signals (opt-in):** `MujocoBody.contact_monitor = true` enables `contact_started(other)` and `contact_ended(other)`, where `other` is a `MujocoBody` handle or the Godot node owning a shared, mirrored or adopted geom. They're emitted after write-back (§7.1, point 6). Off by default, like `RigidBody3D.contact_monitor`, because tracking contact sets costs time.

### 5.5 `MujocoWorld` (extends `Node`), optional
At most one per `World3D`; a second is an error. Without it, the world uses Project Settings.

| Property | Project Setting | Default | Notes |
|---|---|---|---|
| `timestep` | `physics/mujoco/timestep` | 0.002 | MuJoCo substep. Ticks that aren't a whole number of substeps (e.g. under `Engine.time_scale`) carry the remainder to the next tick (§7.1). |
| `integrator` | `.../integrator` | `IMPLICITFAST` | `EULER`, `RK4`, `IMPLICIT`, `IMPLICITFAST`. |
| `solver`, `iterations`, `tolerance` | `.../solver`, ... | `NEWTON`, 100, 1e-8 | |
| `cone`, `impratio` | `.../cone`, `.../impratio` | `PYRAMIDAL`, 1.0 | |
| `gravity` | — | the World3D's physics space gravity | Followed every tick, so a gravity change through `PhysicsServer3D` (`AREA_PARAM_GRAVITY` of the space) reaches MuJoCo too. `custom_gravity = true` uses this property instead. |
| `step_mode` | `.../step_mode` | `PHYSICS_TICK` | `PHYSICS_TICK` or `MANUAL` (§7.7). |
| `paused` | — | false | The world also stops while the SceneTree is paused, like Godot's physics server, unless this node's `process_mode` is `ALWAYS`. |
| `share_static_geometry`, `share_layers`, `share_radius` | `.../share_*` | true, layer 1, 0 | §6.4. `share_radius` 0 shares everything on the layers. |
| `mirror_layers` | `.../mirror_layers` | layer 1 | Layers whose moving Godot bodies get mirrors (§7.3). |
| `adoptable_layers` | `.../adoptable_layers` | layer 1 | Layers whose `RigidBody3D`s may be adopted (§7.5). |
| `adoption_pool` | `.../adoption_pool` | `{"box": 8, "sphere": 4, "capsule": 4, "cylinder": 4}` | Spare bodies compiled into the world. |
| `mirror_pool` | `.../mirror_pool` | `{"box": 16, "sphere": 16, "capsule": 8, "cylinder": 8}` | Spare mocap bodies for mirrors that appear after compiling (§7.3). |
| `background_recompile` | `.../background_recompile` | true | Compile on a worker thread and swap when done (§6.5). |
| `proxies` | `.../proxies` | true | §7.2. |
| `threaded` | `.../threaded` | false | §7.6. |
| `debug_draw` | — | 0 | Flags: geoms, collision geoms, contacts, contact forces, centers of mass, joint axes (with limit ranges), interaction volumes, adopted bodies, body frames, sites. Meshes are drawn as edges (collision meshes as their hull), height fields as a grid. Drawn in the editor too. |
| `options_source` | — | empty | Optional `NodePath` to a `MujocoModel3D`. Its model's `<option>` values seed every world setting not changed on this node or in Project Settings. |
| `arena_size` | `.../arena_size` | 0 | MuJoCo's arena (`memory`) in bytes. 0 sizes it automatically from the models' own `<size memory>` values plus headroom for shared geometry, mirrors and the adoption pool. |

**Model options:** a model's own `<option>` (timestep, integrator, ...) is ignored in favour of the world settings, unless the model is the `options_source`. A value the model changed from MuJoCo's default that also differs from the world setting is logged once per model. An explicit source avoids worlds whose physics changes silently when a second robot is added.

**Timestep and tick rate:** the timestep is fixed (0.002 s by default) and independent of `physics_ticks_per_second`, so a model behaves the same at any tick rate. Ticks run a varying whole number of substeps: at 60 Hz, 8, 8, 9 (8.33 on average).

**Project Settings** are registered by the milestone that implements them, so none of them does nothing.

| Method | Notes |
|---|---|
| `step(substeps := -1)` | `MANUAL` mode: advance N substeps (-1 = one tick) and sync. |
| `get_sim_time() -> float` | MuJoCo time, independent of wall time. |
| `reset()` | Every instance to its initial state; adopted bodies released. |
| `save_mjcf(path) -> Error` | The compiled world as MJCF, to reproduce it in MuJoCo's own `simulate` viewer. The models' files are written next to it under the names it uses. MJCF stores rounded numbers, so a reload reproduces trajectories closely, not bit for bit. |
| `save_state() -> PackedByteArray` / `load_state(state)` | Full physics state (`mj_getState` / `mj_setState` with `mjSTATE_INTEGRATION`), plus adoption assignments and the substep remainder. Restoring is valid for the same compiled world; a state from another world is rejected. For resets, rewinding and determinism tests. |
| `get_stats() -> Dictionary` | Step time, substeps, contacts, solver iterations, recompiles, adopted bodies. |
| `cast_ray(from, to, include_static := true, exclude := null, groups := 0x3f) -> Dictionary` | Exact ray query on MuJoCo's geoms (`mj_ray`): position, normal, distance, collider, body and geom handles. Godot's raycasts hit the proxies, which approximate meshes by hulls. |

Signals: `compiled`, `compile_failed(message: String)`, `stepped(sim_time: float)`, `body_adopted(body: RigidBody3D)`, `body_released(body: RigidBody3D)`.

The world itself (spec, model, data, sync) is an internal object created on demand per `World3D`, whether or not a `MujocoWorld` node exists.

### 5.6 Building and editing models in code
`MujocoModel` exposes the `mjSpec` element tree:
- **Element classes:** `MujocoSpecBody`, `MujocoSpecJoint`, `MujocoSpecGeom`, `MujocoSpecSite`, `MujocoSpecActuator`, `MujocoSpecSensor`, `MujocoSpecEquality`, `MujocoSpecTendon`, `MujocoSpecKeyframe`, `MujocoSpecMesh`, `MujocoSpecMaterial`. Their properties mirror the `mjs*` structs.
- **Methods:** `get_world_body()`, `find_body(name)` (and the same for each element type), `MujocoSpecBody.add_body()`, `add_joint()`, `add_geom()`, `add_site()`, and so on; `MujocoModel.add_actuator()`, `add_sensor()`, `add_mesh(name, vertices: PackedVector3Array, faces: PackedInt32Array)`; `attach(child: MujocoModel, at: MujocoSpecBody or MujocoSpecSite, prefix: String)`.
- **Effect:** editing a model's spec marks its instances for recompile (§6.5).
- **Implementation note:** the bindings are generated at build time from the pinned `mjspec.h` by a script in the repository, so they track the pinned MuJoCo version without hand-written accessors. String vectors are read and written only through MuJoCo's C accessors (`mjs_getInStringVec`, `mjs_setInStringVec`), because the official binary's C++ runtime layout needn't match the extension's.
- **Serialization:** a model edited in code saves its spec (as MJCF text) when the resource is saved.

### 5.7 `MujocoController` (extends `Node`)
Robot controllers usually run at the substep rate (500–1000 Hz), not the 60 Hz tick. A `MujocoController` child of a `MujocoModel3D` is called between substeps:
- **Virtual method:** `_substep(model: MujocoModel3D, dt: float)`, called after MuJoCo computes positions and velocities for the substep and before it integrates (MuJoCo's control callback, `mjcb_control`). Handle reads and `control` writes inside it act on that exact substep. It runs only inside steps, not in the extra forward passes the world makes for write-back or after handle writes.
- **Thread:** the physics thread by default. Inside `_substep`, only the model's handles and arrays may be used; the scene tree must not be touched.
- **`thread_safe` property** (default false): the author promises `_substep` follows that rule. `threaded = true` (§7.6) moves controllers to the worker thread only when every controller in the world is `thread_safe`. Otherwise the world steps on the physics thread and warns once, naming the controllers that aren't.
- **Cost:** GDScript is fine for a few joints at 500 Hz. For heavier control, a controller can be written in C++ or C# through the same virtual method.
- **Order:** controllers run in tree order. MuJoCo's own actuators (position and velocity drives) need no controller and are the cheapest way to hold joints.

## 6. Building the MuJoCo world

### 6.1 Pipeline
For each `World3D` with at least one `MujocoModel3D`:
1. Create an empty root `mjSpec` and apply the world settings.
2. **Attach instances** to the root world body at their transforms, rotated by `up_axis`, with prefix `<instance path>/`, the node path relative to the current (or edited) scene root, e.g. `Arm/`. Each instance's model spec is copied first, so instances of one model don't affect each other, and its `overrides` are applied to the copy. Keyframes are removed from the copy (§6.2). The contents of the copy's world body are wrapped in one frame, and that frame is attached: attaching a world body directly would turn it into a body, and its free joints would no longer be top level.
3. **Attach nested instances** the same way, to their attachment's body (a site attachment uses the site's body and pose), with their own path as prefix (`Arm/HandMount/Gripper/`).
4. **Add shared static geometry** (§6.4), mirrors (§7.3) and the adoption pool (§7.5) to the root.
5. `mj_compile`. On failure, emit `compile_failed` with MuJoCo's message and the instance, element and override key involved.
   World elements map back to their instance by prefixed name. Each model keeps a copy of its spec in which unnamed elements get internal names (`__joint3`), compiled on its own as the *reference model*, which also defines the instance's own array layout and keyframes.
6. Allocate `mjData`; instances that existed before the recompile keep their state, new ones get their keyframe and `initial_joint_positions`; then run `mj_forward`.
7. Create proxies and visuals (§7.2, §8).

### 6.2 Composition
- **Attachment point:** a nested instance is attached to the body or site its attachment follows. The attachment frame is `offset_transform` (§5.3) times the nested instance's transform relative to the `MujocoAttachment3D`, in the body's (or site's) frame, times the up-axis difference (§5.2). Changing it at runtime moves the nested root bodies like a welded instance (§6.5).
- **Attached content:** the child model's world body contents (bodies, and the assets, defaults, actuators, sensors, tendons and equalities they reference) become part of the parent, through `mjs_attach`.
- **Keyframes belong to instances.** Each instance's initial state comes from a keyframe of its own model (`keyframe`) plus `initial_joint_positions`. After compiling, the world writes each instance's slices of `qpos`, `qvel`, `act`, `ctrl` and mocap poses from its own model's keyframe, read from the instance's spec copy before attachment. Keyframe merging inside `mjs_attach` isn't relied on. A whole-world snapshot is `MujocoWorld.save_state()`.
- **Free joint on the child root:** a child model whose root has a free joint can't be attached to a body (compile error, unless an override removes the free joint).

### 6.3 Collision filtering
Godot's `collision_layer` / `collision_mask` and MuJoCo's `contype` / `conaffinity` are the same thing: both are 32-bit, and both make A and B collide if `A.mask & B.layer` or `B.mask & A.layer`. They map one to one.
- **Model geoms** keep their MJCF bits (MuJoCo's default 1/1 is Godot's layer 1), unless the instance sets an override.
- **Shared static geoms** keep their Godot body's layers.
- **Proxies** use their MuJoCo geoms' bits.
- **Mirrors** don't collide with shared static geoms or other mirrors, which is Godot's job. No collision bit is reserved for this. MuJoCo never collides geoms of bodies welded together, and both shared static geoms (on the world body) and mocap bodies (jointless children of the world) are welded to the world. So those pairs are skipped by MuJoCo itself, and every user layer stays available. M4 verifies this (MuJoCo 4.0.1: no such contacts); if a MuJoCo version behaves differently, the fallback is `exclude` pairs, not a reserved bit.

### 6.4 Shared static geometry
- **Included:** `StaticBody3D` collision shapes on `share_layers`, within `share_radius` of any MuJoCo body if set, in the same `World3D`.
- **Placement:** fixed geoms on the root world body, at their global transforms.
- **Changes:** adding or removing a shared static body or one of its collision shapes (SceneTree `node_added` / `node_removed`), editing a shared shape resource (`changed`), or moving a shared body or changing its layers triggers a recompile. Godot has no transform-changed signal for nodes the addon doesn't own, so shared bodies' transforms and layers are compared each tick (a few comparisons per shared body).
- **Not shared:** `AnimatableBody3D` (a `StaticBody3D` that moves; mirrored in M4). `share_radius` is measured from instance origins, grown by each model's extent; height maps and world boundaries are always shared.
- **Friction** comes from the body's `physics_material_override`. Shared geoms are in geom group 5.

**Shape mapping** (also used for mirrors and adoption):

| Godot shape | MuJoCo geom | Notes |
|---|---|---|
| `BoxShape3D` | box | half-extents = size / 2 |
| `SphereShape3D` | sphere | |
| `CapsuleShape3D` | capsule | Godot's axis is Y, MuJoCo's is Z: a fixed 90° rotation in the geom frame. Godot's height includes the caps. |
| `CylinderShape3D` | cylinder | Same rotation. |
| `ConvexPolygonShape3D` | mesh | Vertices passed in memory; MuJoCo uses the convex hull. |
| `HeightMapShape3D` | hfield | Static geometry only. Elevations are normalized by MuJoCo; the geom sits at the lowest height. |
| `WorldBoundaryShape3D` | plane | Static geometry only. |
| `ConcavePolygonShape3D` | meshes | Convex prisms behind the faces, coplanar neighbours merged (DECISIONS.md D64): the surface is exact, floors and walls become a few pieces. Static and mirrored bodies. |

**Contact parameters:** a Godot body's geoms (shared, mirrored, adopted, coupled) take sliding friction and bounce from its `PhysicsMaterial`, and optional `mujoco_*` metadata on the body sets torsional and rolling friction, `condim`, priority, `solref`, `solimp`, margin and gap (DECISIONS.md D65).

**Scale:** uniform scale is baked into the geom size. Non-uniform scale is supported for convex meshes (vertices are transformed) and boxes (shared as a convex mesh of their corners), and skipped with a warning for other primitives.

### 6.5 Runtime changes: what triggers a recompile
| Change | Handling |
|---|---|
| Instance added or removed; `model` or `up_axis` changed; model reloaded or its spec edited; an override that changes structure (adding or removing elements, changing a geom or joint type); shared static body added, removed or moved | Recompile in the background (below), keeping the state of joints and bodies that still exist. |
| Mirrored body added, removed, or its layers or shapes changed | No recompile: its shapes take spare mirror bodies from the mirror pool (§7.3). A removed mirror is parked. |
| Override or handle write of a numeric parameter: geom size (primitives), friction, `solref`, `solimp`, mass, inertia, center of mass, damping, stiffness, armature, limits, gains, ranges; world settings | Written to `mjModel` / `mjOption` directly; derived fields updated (`geom_rbound`, `geom_aabb`, `mj_setConst`). No recompile. |
| Welded instance moved | Its root bodies' `body_pos` / `body_quat` updated directly. No recompile. |
| Joint positions and velocities, body velocities, controls, applied forces | Written to `mjData`. |

**Recompiles are logged** with their reason and counted in `get_stats()`. They are meant for occasional changes, like spawning a robot, not every frame.

**Background recompiles.** MuJoCo's compiler takes about 50 ms per Menagerie robot even with its mesh cache (measured: Panda + Go2 recompile in ~150 ms), which would be a visible hitch. So the world prepares the new spec on the main thread (it reads the scene), compiles it on a worker thread while the current model keeps simulating, and swaps at the start of the first tick after the compile finishes, carrying the state over at that moment. Changes therefore take effect a few ticks late (the compile time), with no frame hitch. Exceptions, which compile synchronously: the first compile of a world, any access that needs an element that isn't compiled yet (e.g. a handle of an instance added this frame), `MANUAL` mode, the editor (debounced), and the Project Setting / `MujocoWorld` property `background_recompile = false` (for strict determinism).

**Targets:** no frame hitch from recompiles (background); a mirror taking pool spares, a runtime override or an adoption costs under 0.1 ms.

## 7. Simulation loop and interaction

### 7.1 Order within one tick (`PHYSICS_TICK`)
The world runs on `SceneTree.physics_frame`, which Godot emits before any node's `_physics_process`, so before user scripts regardless of priority. Godot's physics server steps after the physics callbacks of the same tick; a test confirms this order with `physics/3d/run_on_separate_thread` both off and on. The tick length is `Engine.time_scale / physics_ticks_per_second`. Nothing steps while the SceneTree is paused (§5.5).
1. **Recompile** if changes are pending.
2. **Adoption pass:** adopt and release bodies (§7.5).
3. **Inputs from Godot:** mirror poses and velocities (from Godot physics as of the previous step), controls, applied forces, handle writes.
4. **Step:** add the tick length to an accumulator and run `floor(accumulator / timestep)` substeps, keeping the exact remainder for the next tick. With the default 60 Hz tick and 2 ms timestep that's 8, 8, 9 substeps; under `Engine.time_scale` the count varies, with no drift. `MujocoController._substep` runs inside each substep (§5.7). After the substeps, one `mj_forward` makes positions, sensors and contacts describe the integrated state (after `mj_step` they describe the start of the last substep); it doesn't change the state or the solver warm start, so trajectories are identical to plain `mj_step` loops.
   - **Mirror poses** come from the end of Godot's previous step, which is in the past for every substep of this tick. They're extrapolated across the substeps with the body's linear and angular velocity, so mirrors don't trail by a tick.
5. **Write-back:**
   - attachments, visuals and adopted bodies get their global transforms; physics interpolation smooths rendering, and teleports call `reset_physics_interpolation()`;
   - proxy targets are set (§7.2);
   - sensor values and contact data are refreshed.
6. Emit `stepped`.
7. **Godot's physics step** (outside the addon) moves Godot bodies against the proxies.

**Latency:** Godot bodies react to MuJoCo bodies with the same-tick poses. MuJoCo sees Godot bodies one tick late. Both are documented.

### 7.2 Proxies (MuJoCo → Godot)
- **Creation:** for each MuJoCo body with collision geoms, a body in `PhysicsServer3D` with `BODY_MODE_KINEMATIC`. Its shapes come from the geoms (box, sphere, capsule, cylinder, convex mesh map back to Godot shapes; ellipsoids become convex hulls; planes become world boundaries and height fields triangle meshes, on a static proxy body, since MuJoCo only allows them on static bodies). Each flex that collides gets a kinematic proxy holding its surface as a triangle mesh, rebuilt every tick (DECISIONS.md D66, D67).
- **Updates:** its transform is set every tick through `PhysicsServer3D` on the proxy body's RID (kinematic state), never through node properties. Godot derives its velocity, so Godot bodies get pushed correctly.
- **Why the server path:** with physics on a separate thread, positioning `AnimatableBody3D` nodes from scripts can silently fail to move them (observed in the predecessor demo project with `sync_to_physics` on). Every kinematic update in this addon (proxies, adopted bodies, mirrors' Godot side) goes through the server, and M3 tests it with the separate physics thread on.
- **Query results:** each proxy reports a `MujocoBody` handle as its collider object (`body_attach_object_instance_id`), so `intersect_ray` and similar queries return something meaningful (`result.collider.name`, `result.collider.instance`, the `MujocoModel3D`).
- **Layers:** a proxy's collision layer and mask are the union of its body's collision geoms' `contype` and `conaffinity` (Godot's layers are per body). Proxies exist at runtime only.
- **No loops:** proxies are never mirrored back into MuJoCo.

### 7.3 Mirrors (Godot → MuJoCo)
- **Included:** `AnimatableBody3D`, `CharacterBody3D`, and `RigidBody3D`s that aren't adopted, on `mirror_layers`. Each gets a mocap body with its shapes (§6.4 mapping).
- **Updates:** the body's pose and velocities are read from `PhysicsServer3D` once per tick (the end of Godot's previous step) and the mocap pose is set before every substep, extrapolated with those velocities (§7.1 point 4).
- **Reaction coupling** (`coupling = REACTION`, the default; DECISIONS.md D53): a dynamic `RigidBody3D` near MuJoCo bodies is represented by a free spare with its mass and inertia instead of its massless mirror. Each tick the spare starts from the Godot body's state, MuJoCo resolves its contacts with MuJoCo bodies using both masses, and the spare's momentum change is applied to the Godot body as an impulse; Godot stops resolving that body against the proxies meanwhile (collision exceptions). Momentum across the two engines is conserved. `KINEMATIC` keeps the massless mirror (each engine sees the other's body as infinitely heavy). Spares come from `coupling_pool` (default `{"box": 4, "sphere": 4, "capsule": 2, "cylinder": 2}`); with none free, the body stays a massless mirror (warned once).
- **Mirror pool:** bodies present when the world compiles get exact mirrors compiled in. Bodies that appear later take spare mocap bodies from a pool compiled into the world (`mirror_pool`, default `{"box": 16, "sphere": 16, "capsule": 8, "cylinder": 8}`), one per shape: primitives map exactly, other convex shapes become their oriented bounding box until a background recompile compiles the body's exact shapes (D64); otherwise no recompile. A removed mirror's bodies are parked (moved away, collisions off) and returned to the pool. When the pool runs out, the world schedules a background recompile, which compiles the current mirrors exactly and refills the pool; until then the new body isn't mirrored (warned once).
- **Changes:** layers or shapes of a mirrored body changing re-assign its pool spares; motion never recompiles. Shapes map as in §6.4, relative to the body; height maps and world boundaries are static geometry only.
- **Contacts** with a mirror report the Godot node as `other` (§5.4). `MujocoWorld.get_contact_pairs()` lists all current contacts by geom and body name, for debugging.
- **Behaviour in MuJoCo:** mirrors push MuJoCo bodies; MuJoCo doesn't push them back. A robot driving into a door or a Godot crate outside its interaction volume is blocked.

### 7.4 Interaction volumes
Each instance with `interaction_radius > 0` has an interaction volume: the union of its collision-bearing bodies' bounding spheres, grown by `interaction_radius`. With `debug_draw`, volumes are visible.
- **Detection:** every tick, `PhysicsDirectSpaceState3D.intersect_shape` with each grown sphere, filtered to `adoptable_layers`.
- **Cost:** one shape query per body with collision geoms; bounded by the robot's body count, not the scene size.

### 7.5 Adoption (Godot `RigidBody3D` → MuJoCo and back)
**Per-body policy:** the metadata key `mujoco_adoption` on a `RigidBody3D` chooses how it's adopted. Metadata keeps plain Godot bodies free of addon types.

| Value | Behaviour |
|---|---|
| `"approximate"` (default) | Uses a pool spare (below). A single primitive shape maps exactly. Anything else (several shapes, convex meshes) gets the best-fitting primitive: whichever of box, capsule, cylinder or sphere, fitted to the shapes' oriented bounds, has the volume closest to the shapes' convex hull. |
| `"exact"` | The first adoption recompiles the world once, adding a dedicated body with the exact shapes (convex meshes included), keyed by the body's shapes. Later adoptions of that body, or of any body with identical shapes, reuse it without recompiling. For objects whose shape matters, like grasped tools. |
| `"never"` | Never adopted; stays mirrored. |

**Adopting** a `RigidBody3D` that enters a volume:
1. **Pick a spare:** a free pool spare of the chosen primitive type, or the body's dedicated `"exact"` slot. If no spare of that type is free, the body stays mirrored and a warning is logged once.
2. **Configure the spare:** write the geom size, friction and collision bits into `mjModel`. Mass, center of mass and inertia (principal moments and axes) are copied from the Godot body's actual physics state (`PhysicsDirectBodyState3D`), not recomputed from the approximating shape, so momentum carries over exactly. Then update the derived fields.
3. **Hand over the state:** copy the pose and velocities into the spare's `qpos` / `qvel`.
4. **Freeze the Godot body** (`freeze = true`, `freeze_mode = KINEMATIC`) and drive its transform from MuJoCo every tick, through the server like proxies (§7.2). As a frozen kinematic body it still pushes Godot bodies, so it needs no separate proxy.

**Releasing** a body when it has left every interaction volume and moved slower than a threshold for a number of ticks (both settings): unfreeze it, copy its velocities back, and return the spare to the pool. Spares are parked far away with collisions disabled and gravity compensated while unused; a body's `gravity_scale` maps to the spare's `gravcomp` (1 - gravity_scale). Spares are only compiled into worlds with an instance whose `interaction_radius` is above zero (each is a free body, 6 dofs). Adopted bodies are carried across recompiles.

**Guarantees:** handovers in either direction conserve linear and angular momentum to floating-point accuracy: exactly from Godot to MuJoCo (the body's mass, center of mass and full world inertia tensor are taken from its physics state and decomposed in double precision), and to Godot's single-precision storage of velocities from MuJoCo to Godot (~1e-8 relative). Adoption never recompiles, except the one-time `"exact"` setup. `body_adopted` / `body_released` are emitted, and `adopt(body)` / `release(body)` on `MujocoWorld` force a handover.

### 7.6 Threading
- **Default (`threaded = false`):** MuJoCo steps on the physics callback thread.
- **`threaded = true`:** MuJoCo steps tick N+1 on a worker thread while the engine continues. Write-back uses double-buffered results, so poses lag one more tick. Inputs are captured at the start of the tick. Requires every `MujocoController` in the world to be `thread_safe` (§5.7); otherwise the world stays on the physics thread and warns.
- **Rule:** the worker never touches the scene tree or the physics server; only the sync step on the physics thread does.

### 7.7 Manual stepping and determinism
- **`MANUAL` mode:** MuJoCo advances only in `MujocoWorld.step()`, which also runs the interaction steps (§7.1, points 2–6). Users can run faster or slower than real time, or step-lock to external code.
- **Determinism:** a world with no mirrors, proxies or adoption is deterministic for identical inputs (MuJoCo on one thread). With interaction, determinism also depends on Godot's physics engine, which is documented as best-effort.

## 8. Visuals

With `visuals = NODES` or `SERVER`, an instance draws its model's visual geoms (those in `visual_groups`) from the compiled `mjModel`:
- **Meshes** are built as `ArrayMesh`es from MuJoCo's mesh data (vertices, normals, texture coordinates, faces), once per mesh asset, and shared between instances of the same model.
- **Primitives** use Godot's primitive meshes. **Height fields** are grid meshes built from the compiled data.
- **Deforming elements** (flexes, spatial tendons, skins) are one mesh each, rebuilt every tick in world coordinates (DECISIONS.md D67).
- **Materials** map MuJoCo `rgba`, texture, `specular`, `shininess` and `reflectance` to `StandardMaterial3D` (approximate). Textures are built from MuJoCo's texture data.
- **`NODES` (default):** internal `MeshInstance3D` nodes (not saved with the scene), driven like attachments. They're nodes so that Godot features working on nodes (layers, visibility ranges, GI, occlusion, editor picking, other addons, node-based sensors) apply. Typical robots have tens to a few hundred visual geoms, which nodes handle easily.
- **`SERVER`:** one `RenderingServer` instance per visual geom, with no nodes, and with transforms written in one batch per tick. For models with thousands of visual geoms. Node-based features don't see these visuals, and the inspector says so.
- **Godot-side visuals** recorded by the importers (§5.1.1, e.g. Collada meshes from a URDF) are instantiated as scenes on internal attachments at their recorded body and pose, so they render exactly like model visuals in both modes.
- **Customizing visuals:** custom visuals go on attachments with `visuals = NONE`. Importing a model as an editable scene ("Import As: MuJoCo Model as Scene") produces exactly that: a `MujocoModel3D` root with `visuals = NONE` and one `MujocoAttachment3D` per body with real `MeshInstance3D` nodes, edited like an inherited glTF scene. This replaces per-instance `visual_layers` / `material_override` properties.

## 9. Editor support

### 9.1 Tools
- **Inspector for `MujocoModel3D`:** the override properties (§5.2) give the model's elements, with editable values, highlighting of overridden values and per-value revert, through Godot's standard inspector. An inspector plugin adds a summary, the body tree, a "Reimport model" button, which reimports the model's source file, to pick up changes to included files and meshes (§5.1.1), and "Save as MJCF...".
- **Gizmos:** body frames, joint axes and limit arcs, sites, and the instance's model drawn in its initial state, so scenes can be laid out without running. Provided by the `debug_draw` flags, which also draw in the editor (DECISIONS.md D41, D71).
- **Joint gizmo:** a selected `MujocoModel3D` has a handle per named hinge and slide joint; dragging one poses the joint (it writes `initial_joint_positions`, undoably). Selecting a body or joint in the inspector's body tree, or clicking a body in the viewport, highlights it. Clicking a robot selects its node (D76).
- **Dropping model files into the 3D viewport** creates a `MujocoModel3D` where they're dropped, as for scenes (D75).
- **Validate:** compiles the `World3D`'s MuJoCo world in the editor and lists errors with instance, element and override key. The editor compiles live (§9.3), so this is continuous rather than a button (D42). Each instance's problems are also its node's configuration warning in the Scene dock (D75).
- **Save as MJCF:** on a `MujocoModel`, writes its spec back to a file (the deliberate way to change a source model). On the world, `save_mjcf()`.
- **Runtime debug draw:** the `debug_draw` flags.

### 9.2 Convex decomposition helper
An editor tool (MuJoCo menu item in Project → Tools, acting on the selected nodes), a scripting API (`MujocoConvexDecomposition.decompose()`, `decompose_collision_shape()`, `decompose_tree()`), and an import option on Godot's 3D scene importer (`mujoco/decompose_concave_collision`), that replaces a `ConcavePolygonShape3D` with several `ConvexPolygonShape3D`s using Godot's V-HACD. Without explicit settings it allows up to 32 pieces with a strict concavity (Godot's own defaults produce a single hull). The editor tool is one undoable action. The result is cached in the scene as resources, so nothing is decomposed at runtime, and the same colliders serve Godot physics and MuJoCo. Its settings are exposed, and the docs warn that thin architecture may come out slightly bloated.

### 9.3 Behaviour in the editor
- **The world compiles in the editor but never steps.** Compiling gives gizmos, attachments and visuals the model's initial state (keyframe and `initial_joint_positions`), so scenes can be laid out without running.
- **Recompiles are debounced** while editing (e.g. while dragging an instance or typing an override), so the editor stays responsive.
- **Handles are read-only** in the editor. Writes, `step()` and `MujocoController` calls only happen at runtime.
- **Nothing generated at runtime is saved:** proxies, internal visuals and internal attachments are never written into the scene file.

## 10. Errors and validation

Compilation fails with a message naming the instance, element and override key for:
- MuJoCo compiler and parser errors;
- a nested `MujocoModel3D` without a `MujocoAttachment3D` in between, or an attachment naming a missing body or site;
- a child model with a free root joint attached to a body;
- a structural override key that doesn't resolve (numeric keys that don't resolve only warn);
- a mesh that neither MuJoCo nor Godot's importers can load (§5.1.1);
- a second `MujocoWorld` in one `World3D`.

Runtime warnings, each logged once: the solver hitting its iteration limit; contacts near the buffer limit; more than one recompile per second; the adoption pool running out of a spare type; a model `<option>` that differs from the world settings (§5.5); a tick shorter than the timestep (some ticks then run no substep). A tick that isn't a whole number of substeps is normal and not warned about.

## 11. Performance and packaging

### 11.1 Targets, on one desktop CPU core
- A 7-joint arm with a gripper and about 50 shared static geoms: under 0.5 ms per tick at 2 ms substeps and 60 Hz ticks, including sync.
- A 30-joint humanoid on terrain: under 2 ms per tick.
- Sync overhead (proxies, mirrors, attachments, visuals): under 0.1 ms per 10 bodies.
- `get_stats()` reports the measured times so these can be checked.

### 11.2 Not precluding batched simulation
Building the world (§6) is separate from stepping it. A future headless mode could create many `mjData` per `mjModel` (or MJX / Warp batches), with one of them rendered.

### 11.3 Packaging
- **Form:** C++ GDExtension built against `godot-cpp` for the supported Godot 4.x version.
- **MuJoCo:** links the official MuJoCo release, pinned to 4.0.1, because the `mjSpec` API still changes between releases, and the generated spec bindings (§5.6) follow the pin. The extension checks at load time that `libmujoco` is the version it was built against.
- **Platforms:** Linux x86_64 and arm64 first; Windows and macOS later.
- **Layout:** `addons/godot_mujoco/` containing `bin/` (extension and `libmujoco`), `godot_mujoco.gdextension`, editor scripts and icons.
- **Licences:** MuJoCo is Apache-2.0; its licence and notice ship with the addon.
- **Tests:** every acceptance test in §13 runs headless (`--headless`, no rendering needed for physics) in continuous integration, with the separate physics thread both off and on, from one runner script (`tests/run_all.py`). Rendering checks need a display. Export tests use `--export-pack`, which needs no export templates but doesn't copy GDExtension libraries; the test places them next to the engine binary.

## 12. Alternatives considered

| Alternative | Why not |
|---|---|
| **One node per MuJoCo body, joint and actuator, compiled into a spec** (revision 1 of this spec) | Two converters (file → nodes, nodes → spec) to maintain against MuJoCo releases; MJCF features without a node type (tendons, flex, plugins, composites) get lost; the scene and the file can disagree. Keeping the `mjSpec` as the source of truth avoids all three. |
| **The robot as a `Skeleton3D`** (bodies as bones) | Fast single-node updates and Godot's bone tools, but skinned meshes are poorly supported by systems that need rigid geometry (ray-traced sensors, collision, picking), and attachments are simpler to reason about. |
| **Runtime resource loaders for model files** (revision 3), with MuJoCo opening mesh files from disk | Fails in exported games: Godot's scene importers (needed for Collada) only exist in the editor, raw mesh files aren't exported by default, and `res://` paths inside a `.pck` aren't files MuJoCo can open. Importing into a self-contained resource with an in-memory file set works everywhere. |
| **MuJoCo as a `PhysicsServer3DExtension`** (replace Godot physics) | Godot's server API creates, destroys and edits bodies and joints at any time, and its generic joints have no exact MuJoCo counterpart. MuJoCo would recompile constantly, and every Godot physics feature would need reimplementing. |
| **Contact-force feedback** into Godot rigid bodies, instead of adoption | The robot still feels every Godot object as infinitely heavy. Adoption inside interaction volumes gives correct physics in both directions where it matters. |
| **MuJoCo for everything**, including props | Every prop added or removed would recompile the world, and gameplay code expects Godot bodies. |
| **Jolt tuning only** (higher tick rate, more solver steps) | Helps wheeled robots and short chains. It doesn't give exact joints or stiff implicit drives. |

## 13. Milestones and acceptance tests

| Milestone | Scope | Acceptance |
|---|---|---|
| **M1 Core** (done) | `MujocoModel` with MJCF and URDF importers (including mesh conversion, §5.1.1), `MujocoModel3D`, the per-`World3D` world, `PHYSICS_TICK` stepping with the substep accumulator, visuals, attachments, handles, Project Settings, editor behaviour (§9.3) | A simple pendulum's period is within 0.5% of analytic for small swings. A MuJoCo Menagerie arm and a quadruped load with their visuals, and their joint trajectories under the same controls match MuJoCo's `simulate` within 1e-6 rad over 5 s. A URDF with Collada visual and collision meshes imports and renders. An exported build (`.pck`) loads and runs the same models with no source files present. The tick-order test passes with the separate physics thread off and on. At `Engine.time_scale = 0.5`, simulated time stays exactly half of wall time over 60 s. |
| **M2 Composition, editing and control** (done) | Nested instances, `overrides` and override properties (compile time and runtime), spec editing from code, `MANUAL` mode, `MujocoWorld` settings (incl. space gravity and pause), `MujocoController`, `save_state` / `load_state`, contact signals | An arm with a gripper composed in Godot behaves like the hand-merged MJCF in `simulate` within tolerance. A runtime damping override takes effect with zero recompiles. The world's `save_mjcf` output reloads in MuJoCo and reproduces the trajectory within 1e-6 rad over 5 s. A `_substep` PD controller runs at 500 Hz and matches the same controller run inside `simulate`. Loading a saved state and replaying the same controls reproduces the trajectory bit for bit. |
| **M3 Shared geometry and proxies** (done) | Static sharing, shape mapping, collision filtering, proxies, convex decomposition tool | A free-floating MuJoCo box dropped onto shared, decomposed level geometry rests without penetrating more than its margin. A Godot raycast hits a moving arm link and returns its `MujocoBody` handle. A Jolt ball rolled into the arm bounces off it, with the separate physics thread off and on. |
| **M4 Mirrors** (done) | Mocap mirrors of kinematic and non-adopted rigid Godot bodies | An `AnimatableBody3D` door pushes a free MuJoCo object. A wheeled MuJoCo robot can't drive through a Godot `CharacterBody3D`. MuJoCo reports no contacts between mirrors and shared static geoms, or between two mirrors (§6.3). |
| **M5 Adoption** (done) | Interaction volumes, pool, handover both ways, adoption policies; mirror pool; background recompiles | The arm grasps a Jolt `RigidBody3D` box inside its volume and lifts it; the released box comes to rest in Godot physics. Momentum is conserved across each handover within 1e-9 relative. No recompiles happen during the test. An `"exact"` convex-mesh tool recompiles once on its first adoption and never again. |
| **M6 Polish** (done) | Threading, debug draw, inspector plugin, import as editable scene (§14.2 #20), performance targets (§11.1) | Threaded mode behaves identically apart from the documented extra tick of lag. Targets met on the reference machine. |

## 14. Decisions and open questions

### 14.1 Decided (revision 4)
| # | Question | Decision | Where |
|---|---|---|---|
| 1 | How MJCF files are recognized | Imported, not loaded at runtime. `.mjcf`, and `.xml` by root element: `<mujoco>` MJCF, `<robot>` URDF, others left as plain files (D77, replacing the opt-in of D18). | §5.1 |
| 2 | Model `<option>` conflicts | World settings win; `MujocoWorld.options_source` explicitly picks a model whose options seed the world. Arena size is automatic. | §5.5 |
| 3 | Visuals for very large models | `visuals = NODES` (default) or `SERVER` (`RenderingServer`, no nodes), chosen per instance. | §5.2, §8 |
| 4 | Adopting compound or convex bodies | Per-body `mujoco_adoption` metadata: best-fitting primitive by default, `"exact"` with a one-time recompile and cached slot, or `"never"`. | §7.5 |
| 5 | Reserved collision bit for mirrors | None. Mirrors and static geoms are all welded to the world, which MuJoCo never collides; `exclude` pairs are the fallback. | §6.3 |
| 6 | Keyframes of composed models | Instances own their initial state; slices are written after compiling, not merged by `mjs_attach`. | §6.2 |
| 7 | Controller threading | Controllers declare `thread_safe`; threaded stepping only when all do, otherwise it falls back with a warning. | §5.7, §7.6 |
| 8 | Concave Collada collision meshes | Import option `concave_collision`: `HULL` (default, MuJoCo's semantics) or `DECOMPOSE` (V-HACD pieces). | §5.1.1 |
| 9 | Reimporting when included files or meshes change | Manual reimport (Import dock, or "Reimport model" in the inspector). Only the main source file reimports automatically. | §5.1.1, §9.1 |

Deciding question 1 also fixed a revision 3 bug: runtime loading couldn't work in exported games (§12).

### 14.2 Decided (revision 5, after M1)
| # | Question | Decision | Where |
|---|---|---|---|
| 10 | MuJoCo version | 4.0.1: adds C accessors for string vectors, and the spec bindings would otherwise be written against an old API. Checked at load time. | §11.3 |
| 11 | How overrides are edited | Dynamic properties per instance (`joint/joint1/damping`), stored in `overrides`; inspector, undo, revert and animation come from Godot. | §5.2, §9.1 |
| 12 | Gravity | Follows the World3D's physics space gravity every tick, unless the world sets a custom one. | §5.5 |
| 13 | Pause | The world stops while the SceneTree is paused, like Godot physics. | §5.5, §7.1 |
| 14 | Substep cadence | Fixed timestep independent of the tick rate; uneven cadence (8, 8, 9 at 60 Hz) is normal. | §5.5, §7.1, §10 |
| 15 | Attaching models | The child's world-body contents are wrapped in a frame, which is attached; keyframes are removed first; elements map back by prefixed name through a reference model. | §6.1 |
| 16 | URDF static links | Kept by default (`fuse_static` off), so link names stay addressable. | §5.1 |
| 17 | Handle identity | One handle object per element and instance. | §5.4 |
| 18 | Attachment offset | Stored in `offset_transform`; the node's transform is driven. | §5.3 |
| 19 | Posing and driving robots without scripts | `pose/<joint>` and `control/<actuator>` properties: initial state in the editor, live values at runtime, animatable. | §5.2 |
| 21 | Recompile cost | Measured ~50 ms per robot in MuJoCo's compiler: recompiles run in the background and swap when done; spawned and freed mirrors use a pool and never recompile. | §6.5, §7.3 |
| 20 | Editable visuals | An import option producing a scene (instance plus attachments with real mesh nodes), like glTF; replaces `visual_layers`/`material_override`. Done in M6 (DECISIONS.md D43). | §8, §13 |

### 14.3 Open
None.
