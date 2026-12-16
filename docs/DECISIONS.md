# Implementation decisions

Issues found while implementing `docs/SPEC.md` (revision 4) and how they were resolved.
Each entry names the spec section. Entries marked **(user)** were decided by the user.

## Dependencies

### D1. Pinned versions (§11.3)
- **MuJoCo 4.0.1** (since revision 5 of the spec; M1 was first built on 3.17.0, the last 3.x release).
  4.0.1 adds `mjs_getInStringVec`, which removes the main limitation of D14. None of 4.0's breaking
  changes touch the APIs used here (attach, VFS, keyframes, mjSpec editing). It also fixes a sparse-solver bug in 4.0.0.
  Binding the M2 spec-editing classes (§5.6) to 3.x would only have meant migrating them again. All M1 tests gave
  identical numbers on 3.17.0 and 4.0.1.
  The extension refuses to run silently against a different `libmujoco`: it checks `mj_version()` against the
  headers it was built with, and the MuJoCo version is a compile definition so a bump rebuilds everything.
  (A first rebuild after the bump reused objects compiled against the 3.17 headers and gave garbage; that is
  what the compile definition prevents.)
- **godot-cpp 10.0.0-stable**, built with `GODOTCPP_API_VERSION=4.7`, using the `extension_api-4-7.json`
  bundled with godot-cpp. Godot 4.7.1 is a patch release with the same extension API.
- MuJoCo uses 64-bit `mjtSize` for model sizes (`nq`, `nbody`, ...). The code uses `int64_t` for them.

## Stepping

### D2. Default timestep vs. 60 Hz tick (§5.5, §7.1, §10) (user)
The spec says a 60 Hz tick with a 2 ms timestep is "a steady 8 substeps". It is 8.33: the accumulator
runs 8, 8, 9 substeps per tick. The §10 warning "a tick length that isn't a whole number of substeps"
would therefore fire in every default project.
**Resolution:** the default stays 0.002 s, fixed and independent of the tick rate, so a model behaves the
same at any `physics_ticks_per_second`. Uneven cadence is normal and is not warned about. The world warns
once only when a tick is shorter than one timestep (some ticks then run zero substeps, so MuJoCo
visibly stutters). The §7.1 sentence should read "about 8.33 substeps per tick (8, 8, 9)".

### D3. Where the world steps (§7.1)
The spec says the world runs "in the scene's physics callback with a low `process_physics_priority`".
It actually connects to `SceneTree.physics_frame`, which Godot emits before any node's
`_physics_process` regardless of priority. That gives the same guarantee (before user scripts, before
the physics server step) without an internal node in the scene. The tick length is
`Engine.time_scale / physics_ticks_per_second`, which is what Godot passes to physics callbacks.
`tests/tick_order` confirms the order with the separate physics thread off and on.

### D4. Derived quantities after a tick (§7.1 point 5)
After `mj_step`, MuJoCo's positions, sensors and contacts describe the start of the last substep, not the
integrated `qpos`. The world calls `mj_forward` once after a tick's substeps, so write-back, handles and
sensors agree with `qpos`. `mj_forward` doesn't change the state or the solver warm start, so
trajectories are bit-identical to plain `mj_step` loops (checked in C on the Go2 with changing controls over 300 ticks).

### D5. Attaching instances (§6.1 step 2)
`mjs_attach` of a child's world body into a frame turns the world body into a body, so the child's free
joints are no longer top level and compilation fails. The world therefore wraps the contents of the
child's world body (bodies, geoms, sites, cameras, lights, frames) in one frame inside the spec copy, and
attaches that frame to the root world body with the instance prefix. The frame's pose is the instance
transform times the up-axis rotation.
`mjs_attach` also merges keyframes, so they're deleted from each copy before attaching. Instances apply
their own keyframes afterwards (§6.2).

### D6. Mapping world elements back to instances (§5.4, §6.2)
Elements are mapped by prefixed name. Each model keeps an internal copy of its spec in which unnamed
bodies, joints, geoms, sites, cameras, lights, actuators, sensors and tendons get names like
`__joint3`, plus that copy compiled on its own (the *reference model*). The reference model defines
the instance's own ordering of `get_qpos()`, `get_qvel()`, `get_ctrl()` and `get_sensordata()`, which is
the ordering of the model loaded on its own in MuJoCo. Handle addresses (`qpos_address`, ...) are
addresses in those arrays. The user-visible spec and `to_mjcf()` are unchanged.

### D7. Free and ball joint values in handles (§5.4)
The spec says joint values are "scalar, quaternion or Vector3 by joint type" but doesn't cover free
joints. Resolution: hinge and slide use `float`. Ball joints use a `Quaternion` position, and a `Vector3`
velocity (angular, local frame, as MuJoCo stores it). Free joints use a `Transform3D` position (world frame),
and an `[linear, angular]` array of `Vector3`s for velocity and force, both in the world frame.
`MujocoJoint.force` is `qfrc_actuator`, the actuator force at the joint.

### D8. `MujocoAttachment3D.offset` (§5.3)
The spec says the attachment's authored transform is the offset from the body. But the attachment's
transform is driven every tick, and in the editor it snaps to the initial pose (§5.3, §9.3), so an
authored transform in the scene file would be overwritten. The offset is therefore stored in a separate
storage-only property, `offset_transform`. In the editor, moving an attachment updates
`offset_transform` from its new pose relative to the body or site. `offset = false` ignores it.

### D9. Instance prefixes (§6.1)
The prefix is the instance's node path relative to the current scene root (the edited scene root in the
editor), plus `/`, e.g. `Arm/` or `Robots/Arm/`. Duplicate paths, which are possible with nodes outside
the current scene, get `#2`, `#3`, ...

### D10. `MujocoWorld` in M1 (§5.5, §13)
M1 needs the world's time and signals for its tests. So `MujocoWorld` exists in M1 with `get_sim_time()`,
`get_stats()`, `save_mjcf()`, `reset()` and the `compiled`, `compile_failed` and `stepped` signals. Its settings
properties, `step()`/`MANUAL` mode, and state save and load are M2. In M1, settings come from Project Settings only.
`save_mjcf()` also writes the models' files next to the XML, under the names the XML uses, so the output
loads in MuJoCo's own tools. Godot-side visuals (§5.1.1) aren't part of MJCF and aren't written.

### D11. Project Settings registered in M1 (§5.5)
Registered: `timestep`, `integrator`, `solver`, `iterations`, `tolerance`, `cone`, `impratio`, `step_mode`
(only `Physics Tick` works until M2), `arena_size`, `import_xml`, `package_roots`. The settings for sharing,
mirrors, adoption, proxies and threading are registered by their milestones, so no setting does nothing.

### D12. World key
The world map is keyed by the `World3D`'s object id. `World3D.get_rid()` returns an empty RID, because
`World3D` doesn't override `Resource.get_rid()`.

### D13. Model `<option>` warnings (§5.5, §10)
"A model `<option>` that differs from the world settings" is taken to mean a value the model changed from
MuJoCo's default that also differs from the world setting. Every model would otherwise "differ", because
MuJoCo's default integrator is Euler and the world's is `IMPLICITFAST`.

## Import (stages 2 and 3)

### D14. `mjStringVec` across the library boundary (§5.1, §6.1)
`mjStringVec` is a `std::vector<std::string>`. The official MuJoCo binary and this extension don't share a
C++ runtime layout, so touching one directly crashes (`mju_getXMLDependencies` did, on 3.17). String vectors are only
read and written through MuJoCo's C accessors, `mjs_getInStringVec` (new in 4.0.1) and `mjs_setInStringVec`.
`mju_getXMLDependencies` fills a vector we would have to allocate, so the import log lists `<include>` files with its
own scan. Per-face cube textures (`cubefiles`) are supported again since the 4.0.1 pin.

### D15. URDF collision geoms go to group 3 (§5.1.1, §5.2)
MuJoCo's URDF reader puts `<collision>` geoms in group 0 and `<visual>` geoms in group 1. With the default
`visual_groups` (0–2), both would be drawn on top of each other. When `visual_meshes` is on, the URDF
importer moves collision geoms from group 0 to group 3, the Menagerie convention. Geom groups don't
affect physics. With `visual_meshes` off, URDF visuals are discarded, as MuJoCo does by default, and
groups are untouched.

### D16. Godot-side visuals on fused static bodies (§5.1.1)
Since spec revision 5, the URDF import option `fuse_static` is off by default, so this only applies when it's turned on.
MuJoCo's URDF reader turns on `fusestatic`, so bodies without joints (e.g. links behind fixed joints, or
the root link) are merged into their parent when the model is compiled. A visual recorded on such a body
is attached to its nearest ancestor that has a joint, or to `world`, with the static poses composed.
That's exact whether or not MuJoCo ends up fusing the body.

### D17. Converting unsupported meshes (§5.1.1)
- Godot's scene importers only work on files inside the project. Meshes in unsupported formats must be
  inside `res://`; one outside fails the import with a message saying so. STL, OBJ and MSH files can be
  anywhere, because they're read directly.
- Collision meshes become OBJ with all of the scene's triangles, in the frame of the scene's root,
  including Godot's interpretation of the file's `up_axis` and `unit`. MuJoCo uses their convex hull,
  as for any collision mesh (`concave_collision = HULL`). `DECOMPOSE` is accepted as an option but logs a
  warning and uses `HULL` until its milestone.
- Visual meshes reference the scene Godot imported from the mesh file. That scene is a dependency of the
  model resource and is exported with it.
- The importers run after Godot's scene importers (`import_order` 200, scenes are 100), so the scenes
  exist when a model is imported.

### D18. `.xml` files that aren't MuJoCo models (§5.1) (replaced by D77)
With `import_xml` on, the MJCF importer claims every `.xml` file. Godot's import plugins can't decline a file,
so an XML file whose root isn't `<mujoco>` fails its import with "not a MuJoCo file; skipped". Such files are
still in the project, but they have no imported resource. Projects with other XML files should name models
`.mjcf` or keep `import_xml` off. Changing `import_xml` needs an editor restart, because Godot reads
recognized extensions when the importers are registered.

### D19. Imported resource
The importer saves a compressed binary `MujocoModel` (`.res`). The resource holds:
- the MJCF text from `mj_saveXMLString`, with includes flattened, asset directories removed, and file
  names replaced by keys in its file set;
- the file set (`files`: key → bytes);
- the Godot-side visuals;
- the import log, read-only in the inspector.

The text is written after compiling the model against its file set, because `mj_saveXMLString` only writes compiled specs.
For URDF, that means the MJCF is MuJoCo's compiled interpretation (fused static bodies and so on), which
is what simulating the URDF in MuJoCo gives anyway.

## Tests and packaging (stage 4)

### D20. Fresh projects need two import passes
On a project's first `--import`, Godot only discovers the GDExtension during that scan, so the extension's
importers aren't registered yet, and `.mjcf`/`.urdf` files aren't imported. A second pass imports them.
The test runner always imports twice; the README says so. In the editor, this shows up as models needing a
restart (or "Reimport") the first time the addon is added to a project.

### D21. Export test (§13)
The test exports the demo with `--export-pack`, which needs no export templates. It runs the `.pck` with
the Godot binary copied next to it, in a directory that holds only the `.pck`, the binary and the two
shared libraries. `--export-pack` doesn't copy GDExtension libraries; a full export with templates does,
using the `[dependencies]` section of `godot_mujoco.gdextension` for `libmujoco`. The extension finds
`libmujoco` through its `$ORIGIN` RPATH. The test also lists the `.pck` and checks it holds no `.mjcf`,
`.xml`, `.urdf`, `.dae`, `.obj` or `.stl` files.

## M2 (composition, editing and control)

### D22. Spec bindings (§5.6)
`tools/gen_spec_fields.py` turns the pinned `mjspec.h` into field tables (name, kind, offset, count)
at build time; CMake runs it, using the Python that godot-cpp's build already needs. One generic
`MujocoSpecElement` exposes every field as a property (`_get`/`_set`/`_get_property_list`), with a
subclass per element kind for the methods that differ (`MujocoSpecBody.add_body()`, ...,
`MujocoSpecActuator.set_to_position()`).
Value types:
- one number is a `float` or `int`;
- 2 or 3 doubles are a `Vector2` or `Vector3`;
- `*quat` fields are a `Quaternion`, converted from MuJoCo's (w, x, y, z) order;
- `rgba` is a `Color`;
- strings are `String`; string vectors are `PackedStringArray`;
- longer arrays are packed arrays.

Godot's vectors are single precision, so exact values (to reproduce an MJCF file bit for bit) are set
through `PackedFloat64Array`, which every numeric field accepts. A single number sets the first
element of an array, e.g. the linear coefficient of joint `damping`, whose higher polynomial
coefficients stay. Float and int vectors (mesh `uservert`, `userface`) have no C getter, so they're
write-only, through methods like `add_mesh()`. Reading them would mean assuming `std::vector`'s
memory layout across the library boundary (D14).
`attach(child, at, prefix)` copies the child spec into the model. The child's files join the file
set under `attached/<prefix>`, its keyframes are dropped, and a site target becomes a frame at the site's pose.
A model edited in code regenerates its MJCF text when saved.

### D23. Overrides (§5.2, §6.5)
- The runtime table (`src/mujoco_overrides.cpp`) lists the attributes written to `mjModel` without
  recompiling:
  - joint: damping, armature, frictionloss, stiffness, range, springref, margin, solreflimit, solimplimit;
  - geom: friction, rgba, solref, solimp, solmix, margin, gap, condim, contype, conaffinity, priority, and size for primitives (bounds updated);
  - body: mass, diaginertia, gravcomp, pos, quat;
  - actuator: ctrlrange, forcerange, gainprm, biasprm, kp, kv;
  - site: pos, quat, size, rgba;
  - tendon: stiffness, damping, frictionloss, range, margin.

  Mass and inertia changes recompute the model's constants with a scratch `mjData`
  (`mj_setConst` would otherwise reset the simulation's state). `gear` stays compile-time only,
  because `actuator_gear` is sized by outputs in MuJoCo 4.
- Any other attribute is set on the instance's spec copy at compile time: by mjs field name, with MJCF
  aliases (`solreflimit` → `solref_limit`, `diaginertia` → `inertia`) and the actuator shortcuts `kp`/`kv`.
  Changing one at runtime recompiles. An instance with such (structural) overrides gets its own reference
  model, compiled from its overridden copy, so its array layout and keyframes stay right.
- The override properties list the runtime-table attributes of every named element. Unnamed
  elements have internal names and are left out. Values shown are the reference model's until overridden.

### D24. Composition details (§6.2)
- The nested instance's frame is computed from local transforms: site pose × `offset_transform` × the
  instance's transform relative to its attachment × up-axis difference. It doesn't depend on where the
  attachment currently is, so the attachment following its body every tick doesn't move the nested
  instance. A changed local transform (e.g. a new offset) moves its root bodies at runtime, without
  recompiling.
- Attaching to a site attaches to the site's body at the site's pose. Attaching to `world` is supported
  for root parents only.
- The composition test mounts Menagerie's `hand.xml` on `panda_nohand.xml`'s `link7` with the offset that
  reproduces `panda.xml` (z = 0.107 m, +135° about z, because `hand.xml` already turns the hand 180°). It
  matches `panda.xml` as closely as the uncomposed arm does (6.47e-8 vs 6.46e-8 rad).

### D25. Controllers (§5.7)
`mjcb_control` is a process-wide MuJoCo callback. The world sets a thread-local "stepping world" around
its `mj_step` loop, and the callback runs that world's controllers only then. The extra forward passes
(after a tick, after handle writes, after `load_state`) don't run controllers, so `_substep` runs once
per substep, as in MuJoCo's own loop. Handle writes inside `_substep` don't trigger forward passes, and
nothing recompiles during a step. Mass and inertia overrides set inside a step are applied after it.

### D26. World settings, gravity, pause (§5.5)
- `MujocoWorld` properties start from Project Settings. `options_source` seeds a setting from the
  model's `<option>` when the node's value equals the Project Setting and the Project Setting is at its
  built-in default.
- Gravity is read every tick from the World3D's physics space (`AREA_PARAM_GRAVITY` ×
  `AREA_PARAM_GRAVITY_VECTOR` of the space's default area), unless `custom_gravity` is on.
- The world doesn't step while the SceneTree is paused unless the `MujocoWorld` node can process
  (`process_mode` ALWAYS, also when inherited). Without a `MujocoWorld`, it stops.
- `step(-1)` advances one tick's worth through the accumulator, independent of `Engine.time_scale`.

### D27. State save and load (§5.5)
The state is a header plus `mj_getState(mjSTATE_INTEGRATION)`. The header holds a magic number, version,
world signature, substep accumulator, tick and substep counters. In MuJoCo 4, `mjSTATE_INTEGRATION`
includes plastic state and the warm start. The signature hashes the model's sizes and its name buffer,
so a state from a different compiled world is rejected. Replaying the same controls after a load is bit
identical (tested). Adoption assignments join the state in M5.

### D28. Handles and contact signals (§5.4)
Instances cache handles by kind and name, so `arm.body("hand")` always returns the same object, and
signals connect to it. `contact_monitor` registers the handle with the world, which keeps it alive while
monitoring. After a recompile, contact sets restart without emitting, because body ids change. The `other`
argument is the other body's handle; for geoms on a model's world body (e.g. a floor in the model) it is
that instance's `body("world")` handle.

### D29. Pose and control properties (§5.2, revision 5 #19)
`pose/<joint>` (hinge and slide joints) and `control/<actuator>` are dynamic properties, like the overrides.
- **Editor:** they edit `initial_joint_positions` and the new `initial_controls`. The world re-applies the
  instance's initial state and forward kinematics without recompiling. Changing `keyframe` also re-applies
  without recompiling.
- **Runtime:** they read and write the live joint position (through the joint handle, a teleport) and control.
  Setting the initial-state dictionaries at runtime affects the next `reset()`, not the current state.
- **Inspector:** hinge poses use `radians_as_degrees`, within the joint range when limited; controls use the
  control range when limited. Revert goes back to the keyframe value, or `qpos0` and 0.
- **Animation:** AnimationPlayer tracks on `control/` drive a robot through its actuators. Tracks on `pose/`
  place it kinematically.

## M3 (shared geometry and proxies)

### D30. Detecting changes to shared static geometry (§6.4)
The spec planned transform change notifications on shared bodies, so that nothing is polled. Godot only
delivers those notifications to the node itself, and the addon doesn't own the user's `StaticBody3D`s.
The world therefore uses:
- SceneTree `node_added` / `node_removed` for bodies and collision shapes entering and leaving;
- `Shape3D.changed` for edited shape resources;
- a per-tick comparison of each shared body's global transform, layers and shape count.

The comparison is a few operations per shared body (also in the editor, debounced). Each warning about a
shape that can't be shared (concave, non-uniformly scaled sphere, ...) is logged once.

### D31. Convex decomposition (§9.2)
Godot's V-HACD is reached through `MeshInstance3D.create_multiple_convex_collisions()` on a temporary mesh
built from the concave shape's faces. Godot's default `MeshConvexDecompositionSettings` allow one hull with
concavity 1.0, which returns a single convex hull rather than a decomposition. Without explicit settings, the
helper uses up to 32 hulls, concavity 0.001 and resolution 100000. The L-shaped test level splits into 2 pieces.
The hulls come out about 2.6 cm bloated on that level, as §9.2 warns for thin parts.
The editor tool (Project → Tools → "MuJoCo: Decompose Concave Collision Shapes") acts on the selected nodes and
marks the scene unsaved, but has no undo yet. The import post-processor is moved to M6.

### D32. Proxies (§7.2)
- Proxies are server bodies (`BODY_MODE_KINEMATIC`) created after each compile at runtime (not in the editor) and
  moved in write-back with `body_set_state(BODY_STATE_TRANSFORM)`. Godot Physics and Jolt both derive the
  kinematic velocity from that.
- Shape mapping: box, sphere, capsule and cylinder (rotated from MuJoCo's z axis to Godot's y axis) map directly;
  meshes become convex polygon shapes from their vertices; ellipsoids become convex hulls of 144 surface points.
- Godot's collision layer and mask are per body, so a proxy uses the union of its geoms' `contype` and `conaffinity`.
- The collider object is the body's cached handle, which the proxy keeps alive. The spec's `.model` on the
  query result is `MujocoHandle.instance` (the `MujocoModel3D`), because "model" already names the `MujocoModel`
  resource.
- The ball test passes identically with Godot's separate physics thread on and off. Every update goes through
  `PhysicsServer3D`, as §7.2 requires.

### D33. Shape mapping details (§6.4)
- Height maps: MuJoCo normalizes elevations to [0, 1] and scales them by `size[2]`, so the geom sits at the lowest
  height, with `size[2]` = (max - min) × scale. The geom frame is (x, -z, y) of Godot's, and rows are flipped so
  MuJoCo's row 0 (at -y) is Godot's last row (+z).
- World boundaries become infinite planes with z along the plane normal.
- Non-uniformly scaled boxes are shared as convex meshes of their corners. Non-uniformly scaled spheres, capsules
  and cylinders are skipped with a warning.
- Shared geoms take friction from `physics_material_override`, layers from the body, and go to geom group 5.
- `AnimatableBody3D` derives from `StaticBody3D` but moves, so it isn't shared; it is mirrored in M4.
- `share_radius` is measured from instance origins, grown by the largest model extent. Height maps and world
  boundaries are always shared.

## M4 (mirrors)

### D34. Mirrors (§7.3)
- Mirrored types are `AnimatableBody3D`, `CharacterBody3D` and `RigidBody3D` on `mirror_layers` (Project Setting
  `physics/mujoco/mirror_layers`, `MujocoWorld.mirror_layers`, default layer 1). Adopted bodies are excluded from M5 on.
- Each mirror is a mocap body (a jointless child of the world), with geoms from the body's collision shapes mapped as
  for shared geometry (D33), relative to the body.
- Each tick, the world reads `BODY_STATE_TRANSFORM`, `LINEAR_VELOCITY` and `ANGULAR_VELOCITY` from `PhysicsServer3D`,
  synced in the physics frame, also with the separate thread. Before each substep it sets the mocap pose
  extrapolated to that substep's start: position + v·t, and orientation rotated by ω·t (world frame).
- Mirrors don't touch each other or shared static geometry, because MuJoCo skips geom pairs of bodies welded together,
  and mocap bodies and the world body share weld id 0. Verified in MuJoCo 4.0.1 (`tests/mirror_contacts`), so no
  collision bit is reserved (§6.3). The same rule means mirrors don't touch geoms on a MuJoCo model's world body (e.g.
  the floor in a Menagerie scene), which is right, because Godot handles those bodies against Godot's own geometry.
- Proxies are server bodies without nodes, so the node scan never mirrors them back (§7.2).
- Mirror contacts are soft: a robot driving into a mirror stops a few centimetres inside it. In the test, 32 N of wheel
  thrust left the car 2.5 cm inside a `CharacterBody3D`. That is MuJoCo's default `solref`; stiffer contacts are a
  model or override choice.
- `MujocoWorld.get_contact_pairs()` (debugging) lists contacts by geom and body names. Shared geoms are named
  `__static/...` and mirror geoms `__mirror/...`.

## Recompile cost (spec revision 5, #21) (user: "whatever performs better and feels more natural")

### D35. Measurements behind the change
On the reference machine (Intel Core Ultra 7 155U), MuJoCo 4.0.1's `mj_compile` takes ~118 ms for the Panda the first
time and ~50 ms afterwards (mesh cache warm); the Go2 ~45 ms. A full world recompile with both took 146–183 ms
synchronously (mirrors and 200 shared boxes add almost nothing): 4–11 dropped frames at 60 Hz per recompile, and the spec
recompiled for every spawned or freed `RigidBody3D`. The spec's target (< 50 ms for two robots) isn't reachable with full
recompiles, so the targets became "no frame hitch" and "pool operations under 0.1 ms" (§6.5).

### D36. Background recompiles (§6.5)
- **Prepare (main thread, < 1 ms):** reads the scene: instance order, prefixes, frames, attachment targets, overrides
  (duplicated), shared Godot bodies, mirrors, pool spares, file registration.
- **Build and compile (worker thread):** each instance's spec copy, overrides, attach, then `mj_compile`. Model specs are
  copied under a per-model mutex, in case a model is edited meanwhile.
- **Swap (main thread, at the start of the first tick after the compile, ~1 ms):** the old model's state is captured at
  that moment and carried over.
- **Deferred freeing:** freeing the old model takes ~3.5 ms; the next compile job frees it on the worker.

Measured: worst frame during a Panda + Go2 recompile 1.5 ms (steady frames 0.9 ms), against 157–184 ms synchronously.
The compile itself takes ~180 ms on the worker.
- Synchronous compiles still happen for the first compile, any element access of an instance that isn't compiled yet
  (a handle of a just-added instance: `_ready()` code keeps working), `save_state`/`load_state`/`save_mjcf`, `MANUAL` mode,
  the editor (debounced), and `background_recompile = false`.
- Handles of compiled instances keep using the current model while a compile runs. Change polling pauses during a compile,
  because the compile already captured the scene.
- An instance freed during a compile is scrubbed from the in-flight job.
- Two profiling findings fixed along the way:
  - deleting keyframes from each instance copy took 20–24 ms (`mjs_delete`), so each model now caches a keyframe-free
    copy (`MujocoModel::get_attach_spec`);
  - proxy convex shapes were rebuilt from every mesh vertex on each compile, so they now use MuJoCo's own hull vertices
    (`mesh_graph`) and are cached per model across recompiles.

  Visual nodes are reused when an instance's reference model didn't change.

### D37. Mirror pool (§7.3)
- Spare mocap bodies, one geom each (default 16 boxes, 16 spheres, 8 capsules, 8 cylinders), are compiled in parked
  (position y = -10000, collisions off).
- A body that enters the tree after compiling is queued, and handled at the next tick, once its shapes have entered too.
  Each of its shapes takes a spare of the matching type: primitives exactly, others as their oriented bounding box.
  The spare's size, collision bits and friction are written to `mjModel`.
- Freed bodies park their spares. Layer or shape changes re-assign.
- An exhausted pool warns once and schedules a background recompile, which compiles the current mirrors exactly and
  refills the pool.

Measured: 10 spawned bodies in one frame cost a 1.1 ms frame, with 0 recompiles.
- Bug found and fixed: MuJoCo's broadphase uses per-body data computed at compile time (`body_contype`,
  `body_conaffinity`, `body_margin` and the bounding-volume hierarchy `bvh_aabb`). Changing a geom's collision bits or size
  at runtime was therefore ignored by collision detection. That affected the pool and also M2's runtime geom overrides
  and `MujocoGeom.collision_layer`. `refresh_body_collision()` now recomputes them: leaves get their geom's box, inner
  nodes the conservative union.

## M5 (adoption)

### D38. Adoption (§7.4, §7.5)
- **Spares:** free bodies with one primitive geom each (default 8 boxes, 4 spheres, 4 capsules, 4 cylinders),
  parked at y = -20000 with collisions off and `gravcomp = 1`. They are only compiled into worlds where some instance
  has `interaction_radius > 0`, because each adds 6 dofs to every step. Changing a radius between zero and non-zero
  recompiles.
- **Volumes:** each tick, one sphere `intersect_shape` per collision-bearing body of such instances, through the World3D's
  direct space state (valid in the physics frame, also with the separate thread). The sphere radius is that body's
  geom bounds plus `interaction_radius`. Proxies answer as `MujocoBody` handles and are ignored; only `RigidBody3D`s on
  `adoptable_layers` are candidates.
- **Mass properties:** taken from Godot's `PhysicsDirectBodyState3D`, not from the approximating shape:
  - mass is `1 / inverse_mass`;
  - the world inertia tensor is inverted from Godot's inverse tensor, rotated into the body frame, symmetrized and
    eigen-decomposed (`mju_eig3`) into MuJoCo's principal moments and `body_iquat`;
  - the center of mass comes from `get_center_of_mass()`;
  - the inverse weights are set directly, without `mj_setConst`, to keep adoption cheap.

  Velocity: Godot's linear velocity is the center of mass's, MuJoCo's free joint uses the body origin's, so
  v_origin = v_com − ω × r_com. The angular velocity goes into the body frame.
- **Momentum:** Godot → MuJoCo is exact (measured relative error 0). MuJoCo → Godot is limited by Godot storing
  velocities in single precision: measured 2e-8 relative, against the spec's 1e-9, which a standard (single-precision)
  Godot build can't meet. The check compares MuJoCo's momentum with the momentum of the values Godot actually stores.
- **Hand over:** the Godot body is frozen kinematic and driven each tick through `PhysicsServer3D`, also setting the node
  transform so they agree. Its mirror is released. Mirrors and new compiles skip adopted bodies.
- **Release:** after `release_ticks` (default 30) ticks outside every volume with the center of mass slower than
  `release_speed` (default 0.05 m/s; angular speed under 10× that). The body is unfrozen with MuJoCo's pose and
  velocities, the spare parked, and the body mirrored again.
- **Primitive fit (`"approximate"`):** a single primitive maps exactly. Otherwise the candidates are fitted to the shapes'
  bounds in the body frame, and the one whose volume is closest to the shapes' summed volume wins (convex shapes count
  half their box). Computing the true hull volume is left for later.
- **`"exact"`:** slots are keyed by shape resource and local transform. They are requested once (repeat requests while
  compiling are ignored), compiled into every later world, and reused by any body with identical shapes. The test tool
  recompiled once; adopting it again, and adopting another tool with the same shapes, recompiled nothing.
- **Recompiles:** adopted bodies are carried into the new model with their full spare configuration and state.
- **Not yet:** adoption assignments aren't part of `save_state()`, because Godot node references don't serialize into a
  byte array.
- **Test lesson:** a body adopted next to static geometry that's still compiling in the background falls through where
  that geometry will be. Level geometry normally exists first. The grasp test waits for the pedestal's recompile before
  placing the box.

## M6 (polish)

### D39. Performance (§11.1)
Measured headless on the reference machine, median over 600 ticks at 60 Hz with 2 ms substeps:

| Scenario | Median tick | Target |
|---|---|---|
| Panda (9 dofs) + 50 shared boxes | 183 µs | 500 µs |
| MuJoCo's `humanoid.xml` (27 dofs) on a 64×64 height map | 306 µs | 2 ms |
| Sync (write-back, proxies, contact signals) | 1–3 µs per 10 bodies | 0.1 ms |

`get_stats()` reports `step_time_usec`, `sync_time_usec` and `tick_time_usec`. The spec asks for a "30-joint humanoid".
MuJoCo's humanoid has 21 hinges plus a free root (27 dofs) and is fetched at the pinned version (`thirdparty/fetch.sh`);
the target is met with a factor of 6 to spare.

### D40. Threaded stepping (§7.6)
- **Double buffer:** the worker steps `d_back`, and the main thread and handles read `d`.
- **Each tick:** the main thread waits for the step in flight; replays the controls and forces written since onto `d_back`;
  prepares the next step there (pending mirrors, welded moves, adoption, gravity, mirror poses); copies `d_back` into `d`;
  writes back; then starts the next step.
- **Writes:**
  - controls and applied forces go to `d` and a write log, so writing controls every tick never blocks;
  - state writes (teleports, `set_qpos`, `load_state`, `reset`) wait for the step and continue from the latest state;
  - `mjModel` writes (overrides, geom setters) wait for the step.
- **Controllers** run on the worker and see the stepping data through a thread-local pointer, so handle reads inside
  `_substep` are exact. They run there only if every controller is `thread_safe`; otherwise the world steps on the
  physics thread and warns once, naming them.
- **Measured** (`tests/threaded`): the threaded trajectory equals the unthreaded one one tick later, bit for bit. The
  main thread's cost per tick fell from ~260 µs to ~60 µs for the Go2; most of the 60 µs is the `mj_copyData`.

### D41. Debug draw (§5.5, §9.1)
- **One `ImmediateMesh`** (unshaded line list, an internal child of `MujocoWorld`, not saved), rebuilt after each tick's
  write-back, and on the editor's process frame, so the flags also work as editor gizmos.
- **Flags:** `GEOMS` (non-colliding geoms), `COLLISION_GEOMS`, `CONTACTS` (point and normal), `CONTACT_FORCES`
  (1 cm per newton), `CENTERS_OF_MASS`, `JOINT_AXES`, `INTERACTION_VOLUMES`, `ADOPTED_BODIES`, plus two the spec
  didn't list: `BODY_FRAMES` and `SITES`. These cover §9.1's gizmo list (body frames, joint axes, sites) without
  separate `EditorNode3DGizmoPlugin`s. Joint limit arcs and interactive handles aren't drawn.
- **Pool spares** (parked mocap and adoption bodies) are skipped. Meshes and height fields draw as their bounding box.

### D42. Inspector plugin and Save as MJCF (§9.1)
- **`MujocoInspectorPlugin`** adds to a `MujocoModel3D`: a summary line (bodies, joints and dofs, actuators, sensors,
  geoms, meshes, or the model's error), the body tree with each body's joints, "Reimport model" (`EditorFileSystem.reimport_files` on the model's
  source) and "Save as MJCF..." (a file dialog, then `MujocoModel.save_mjcf()`).
- **`MujocoModel.save_mjcf(path)`** writes the spec as MJCF plus every file of its file set next to it, so the
  result is a self-contained model that imports like any other.
- **Validate** (§9.1) has no separate button: the editor already compiles each `World3D`'s world live (§9.3) and
  reports errors with instance and override key through `compile_failed` and the Output panel.

### D43. Import as editable scene (§8, §14.2 #20)
- **Two more importers** (`godot_mujoco.mjcf_scene`, `godot_mujoco.urdf_scene`) for the same extensions, chosen per
  file with "Import As" in the Import dock. The model resource stays the default (lower priority for the scene ones).
- **The scene:** the root is a `MujocoModel3D` with the imported model embedded and `visuals = NONE`; each body that
  has visuals gets a `MujocoAttachment3D`, nested like the bodies; each visual geom (default `visual_groups`, 0–2)
  becomes a `MeshInstance3D` with the mesh and material the generated visuals would use; Godot-side visuals
  (§5.1.1) are instanced under their body's attachment. Everything can then be restyled, relayered or replaced, the
  way an inherited glTF scene is edited. Measured on the Panda: 11 attachments, 58 meshes; attachments follow their
  bodies exactly (error 0) and no generated visuals are built.
- The import options are the model importer's, so a scene can also decompose collision meshes (D44).

### D44. Decomposition: import option, scene post-import, undo (§5.1.1, §9.2)
- **`concave_collision = DECOMPOSE`** (model importers): the spec is compiled once at import; each collision mesh's
  compiled vertices (scaled, centred) go through V-HACD; meshes that come out as more than one piece get one
  vertex-only mesh asset per piece (`<mesh>__part<i>`), and each geom using them becomes one geom per piece on the
  same body, with the original geom's compiled pose and contact, inertia and visual attributes (an explicit `mass`
  is shared equally). Meshes no geom uses any more are removed. Geoms inside a `<frame>` keep one hull, with a
  warning. Checks: a box dropped into a U-shaped mesh rests on top of the hull with `HULL` and inside the U with
  `DECOMPOSE` (`tests/decompose_import`); on the Panda only the finger mesh splits (4 pieces), and every body's
  collision bounds match the original within 0.5 mm.
- **Scene import option:** `MujocoScenePostImportPlugin` adds `mujoco/decompose_concave_collision` (advanced) to
  Godot's own 3D scene importer (glTF, Collada, FBX...), which decomposes the scene's concave shapes (e.g. from
  `-col` nodes) after import.
- **The editor tool is one undoable action:** the first piece replaces the shape (`shape` property), the others are
  added as siblings with `add_child`/`remove_child` and kept alive by the history.

### D45. Freeing server objects before the World3D (§7.2)
Proxies, their cached shapes and the adoption query sphere were freed only when a world state was destroyed. At quit
the world states outlive the `World3D` (they are freed when the extension unloads), and with Jolt, freeing a body
whose space is gone crashes (SIGSEGV on exit in four tests, after their results were printed). These objects are now
freed as soon as a world has no instances and no `MujocoWorld` node, while its space still exists; they're recreated
by the next compile. The test runner now fails the suite if any Godot process dies from a signal.

### D46. Reference models are shared with the bindings (§5.1, §6.5)
Reimporting a model (or editing it in code) frees and rebuilds its reference `mjModel`, but world bindings held it as
a raw pointer until their next compile, so pressing "Reimport model" crashed the editor in `mj_name2id` on the next
frame. The model now holds its reference model in a `std::shared_ptr`, and each binding keeps a copy: the old model
lives until the world rebinds to the new one. The worker's per-instance reference compile (structural overrides) now
uses the world's file set, not the model's, which a reimport could free during a background compile. The editor test
presses "Reimport model" and checks the world recompiles with working handles; on the old code it reproduces the crash.

### D47. Adoption queries exclude proxies (§7.4, §11.1)
The interaction demo measured 7 ms per tick in `_adoption_pass`: one sphere query per link of the Panda, each
overlapping the neighbouring links' proxies, whose convex hulls (hundreds of faces) are expensive to test against a
sphere (~630 µs per query, ~12 hits, none of them adoptable). Proxies are now excluded from the query; the pass costs
~70 µs. The performance test's arm now has an interaction volume, so the measured tick includes the query (241 µs
median against the 500 µs target; the old code fails it).

### D48. Interaction demo
`demo/interaction.tscn` runs every interaction at once: the Panda picks Godot boxes off a pedestal (adopted while held)
and drops them into a Godot bin; Godot balls rain on a Go2 standing under a PD controller (proxies and mirrors); a
Godot `AnimatableBody3D` turnstile sweeps 15 MuJoCo crates around a Godot pen; clicks throw balls. Notes from building it:
- **Menagerie's Panda gripper squeezes with ~1.5 N** at 3 cm (bias −100 N/m on the tendon), so a held box creeps out
  of the fingertip pads during a swing. The demo makes it 10× stiffer with `overrides` on `actuator8`'s
  `gainprm`/`biasprm` (same 0–255 → 0–4 cm mapping).
- **The Go2 model sets `cone = elliptic`, `impratio = 100`**, which the world settings replace (warned); the demo sets
  them on `MujocoWorld`.
- **Released boxes keep the arm's momentum**, so the arm stops before opening, and the bin is placed under the hand at
  the first drop (one background recompile).
- `-- --smoke=<json>` checks every interaction headless; the test runner runs it (threaded stepping on).
- **The stations are nodes in the scene** (`PickAndPlace`, `BallRain`, `TurnstilePen`, each moving as a unit), so the
  editor shows and compiles them and they can be rearranged or edited; the crates are an imported model
  (`demo/models/crates/crates.mjcf`). The pedestal and bin positions are the measured ones relative to the Panda;
  the script only drives the robots, spawns boxes and balls, and handles input.

### D49. Editor icons
`godot_mujoco.gdextension` maps classes to SVG icons in `addons/godot_mujoco/icons/` (`[icons]`), in Godot's
editor palette (3D nodes red `#fc7f7f`, others grey `#e0e0e0`, so the light theme recolours them): `MujocoWorld`
(globe), `MujocoModel3D` (robot arm), `MujocoAttachment3D` (mount ring), `MujocoController` (step response),
`MujocoModel` (grey arm, resources), `MujocoHandle` (target with pointer; the handle classes inherit it) and
`MujocoSpecElement` (page with joint; inherited by the spec element classes). Their `.import` files set
`editor/scale_with_editor_scale` and `editor/convert_colors_with_editor_theme`. The editor test checks the scene
dock shows them instead of the stock Node/Node3D icons.

### D50. Deformables (flex) and tendons
Checked with `tests/flex_probe`: a 2D flex cloth, a 3D trilinear soft cube, a 1D flex cable with a pinned end, and a
spatial tendon, against the same models in standalone MuJoCo 4.0.1.
- **Bug fixed:** flex vertices and nodes attached to the world body (pinned vertices, trilinear/quadratic rest
  shapes) aren't children of the instance's wrapping frame, so they kept model coordinates: the cable's pin landed
  at floor height and the soft cube exploded. They're now transformed by the instance pose before attaching. For a
  nested instance they're placed relative to the world, with a warning. Moving a welded instance at runtime without
  recompiling doesn't move them.
- **MuJoCo 4.0 constraints:** flex elasticity refuses the implicit integrators, and the integrator is a world
  setting, so one soft body means `integrator = Euler` for every instance in the `World3D`; the compile error now
  says so. `<composite>` is gone in 4.0 (cables are 1D flexcomps), and no engine plugins are shipped.
- **Not yet supported:** flexes and tendons have no visuals (nothing draws them), Godot physics doesn't see flexes
  (no proxies), and debug draw doesn't draw them. Visuals and flex proxies came in D67. Mirrors are geoms, so moving Godot bodies do push flexes in MuJoCo.

### D51. Release library and CI
- **Both libraries are built** (`tools/build.sh`): `template_debug` in `build/` and `template_release` in
  `build-release/` (godot-cpp is compiled per target). Before this, release exports had no library to load.
- **The export test runs the release library too:** Godot's editor binary only loads debug libraries, so the
  release build is put in under the debug name next to the exported pack and runs the same demo check. A real
  `--export-release` with the official template runs when the templates are installed, and is skipped otherwise.
- **CI:** `tools/ci.sh` does the whole clean run (fetch, both builds, venv, suite; the pinned Godot binary is
  downloaded when `GODOT` isn't set; `xvfb-run` provides a display for the render check).
  `.github/workflows/ci.yml` (Ubuntu 24.04) calls it and caches the third-party and build trees. The script was run
  locally end to end; the workflow itself hasn't run, since the repository has no remote yet.

### D52. Mouse dragging and debugger monitors
- **`MujocoPerturber`** (a node; runtime only): Ctrl + left drag (modifier and button configurable) raycasts from the
  camera; a hit on a proxy gives the link's `MujocoBody` handle, a hit on an unfrozen `RigidBody3D` grabs that. Each
  physics tick it applies a critically damped spring force from the grabbed point to the cursor (`frequency` 2.5 Hz,
  `damping_ratio` 1), scaled by the grabbed mass (the body's subtree for MuJoCo, like MuJoCo's viewer) and capped
  at `max_acceleration` × mass. The target moves on a camera-facing plane; the wheel pushes the plane. A line shows the
  pull. `grab_at` / `drag_to` / `release` and the `grabbed` / `released` signals allow other input schemes.
  `MujocoBody.get_subtree_mass()` was added for it. Test (`tests/perturb`, real input events): a 1 kg MuJoCo box hangs
  at the cursor with a 9.63 N pull (its weight), an arm link is pulled with 672 N against its servos, a Godot box is
  lifted; no grab without the modifier.
- **A godot-cpp pitfall found by the test:** a bound method returning a `RefCounted` (the body handle) as `Object *`
  made every GDScript call release a reference it never took, and the handle was freed under the proxy that owned
  it (crash at exit). `get_grabbed()` returns a `Variant` built from the `Ref`. No other bound method returns
  `Object *`.
- **Monitors:** `Performance` custom monitors under `MuJoCo/` (tick, step and sync time as TIME monitors; contacts,
  instances, mirrors, proxies, adopted, recompiles, solver iterations), summed over worlds, registered at runtime when
  the server connects to the scene tree and removed when the root leaves it (the server outlives `Performance` at
  shutdown).

### D53. Reaction coupling, and two bugs it exposed
**Coupling.** Before this, a Godot body touching a robot was resolved twice: in Godot against the robot's kinematic
proxy, and in MuJoCo by its massless mocap mirror, each engine treating the other's body as infinitely heavy. In zero
gravity a 0.1 kg Godot ball hitting a free 10 kg MuJoCo box gave the box 38 times the ball's momentum and 14 times its
energy (`tests/coupling`, `--coupling=0`). Now (`coupling = REACTION`, default):
- A dynamic `RigidBody3D` whose mirror comes within reach of a MuJoCo body (bounding spheres plus a speed margin) is
  coupled: a free spare from `coupling_pool` takes its fitted primitive shape, mass and inertia (from Godot's physics
  state, as adoption does) and has gravity compensated (Godot applies gravity). Its mirror stops colliding; Godot stops
  resolving it against the proxies and adopted bodies (collision exceptions).
- Each tick the spare starts from the Godot body's state; MuJoCo resolves its contacts with MuJoCo bodies using both
  masses; the spare's change of linear and angular momentum is applied to the Godot body as impulses before Godot's
  step. MuJoCo's contact forces are equal and opposite, so momentum is conserved exactly across the engines. Threaded,
  the impulse arrives one tick later, like everything else threaded.
- Spares excluded from touching the world body (shared static geometry), mirrors, adoption slots and each other (exclude
  pairs): Godot resolves those contacts. Ten ticks out of reach uncouple it. Adoption takes over a coupled body.
- Measured (`tests/coupling`, zero gravity, ball at 2 m/s): mass ratios 1:2 (threaded and not), 50:1 and 1:100 conserve
  momentum to ≤ 7.5e-8 and never create energy (MuJoCo's default soft contacts are fairly inelastic: 0.33–0.98 of the
  energy remains). The Jolt ball now comes back from the arm at 0.33 m/s instead of 0.72: the arm takes momentum.
- Cost: each spare is a free body (6 dofs) compiled into every world that has instances and mirrors, about 10 µs per
  tick each (the humanoid scene: 306 → 425 µs with the default 12). They are compiled eagerly so spawning never
  recompiles; `coupling_pool` sizes them and `coupling = KINEMATIC` removes them. MuJoCo 4's tree sleeping could make
  parked spares free, but it is a global switch and has no public wake call, so it isn't used.

**Bug 1, adoption has used the wrong mass since M5.** MuJoCo 4 caches mass properties: writing `body_mass` and
`body_inertia` at runtime has no effect until `dof_M0` (and the subtree masses) are updated; MuJoCo's own `mj_setConst`
does it. And a free body compiled as "simple" gets a diagonal-only mass-matrix sparsity, so an off-centre or rotated
inertia can't be represented at all. Adopted bodies were therefore simulated with their spare's compiled mass (a 5 cm
primitive at MuJoCo's default density), not the Godot body's. The adoption momentum check didn't catch it because it
computed momentum from the model's fields, not from the dynamics. Fix: `set_free_body_mass()` writes every cached
field, and spares (adoption and coupling) put their frame at the Godot body's center of mass along its principal axes,
so they stay simple bodies (MuJoCo's fast path) and their diagonal inertia is exact; their geoms are placed relative to
that frame and poses convert through it. Verified against compiled reference models in MuJoCo's Python bindings, and by
the coupling test's momentum balance (which depends on the dynamics, not the fields).

**Bug 2, broadphase boxes in the wrong frame.** `refresh_body_collision()` (geom overrides, pool spares) wrote BVH
boxes in the body frame; MuJoCo's are in the body's inertial frame. For robot links with an offset center of mass,
geom overrides could make MuJoCo miss contacts. It now transforms into the inertial frame.

**Also:** `save_mjcf()` leaves out the integration's internal bodies (pools, slots) and their exclude pairs, so the
file is the user's world. Mirror release and uncoupling wait for a threaded step in flight before writing `mjModel`.

### D54. Behaviour checks of the handovers, and what they found
`tests/momentum`: in zero gravity a spinning-free L-shaped Godot body (offset center of mass, non-diagonal inertia)
hits a free MuJoCo box off-centre; total linear and angular momentum about the origin are computed from each
engine's own velocities and inertia, coupled and adopted (released after the contact), threaded and not.
- **Coupled angular impulse was off.** The torque impulse was the spare's change of angular momentum about its center
  of mass, applied together with a central impulse at the Godot body's center of mass, which isn't where the spare's
  contact impulses accumulated (it moves ~3 cm in a tick). It's now the spare's change of angular momentum about the
  world origin minus `c × J`, with `c` the Godot body's center of mass when the impulse is applied (exact threaded
  too, where that's a tick later). Angular error right after the contact: 2e-3 → 2.8e-4.
- **Explicit `adopt()` / `release()` didn't work with threaded stepping.** They wrote the spare's state into the main
  thread's copy, which the next tick overwrote: the spare stayed parked and the Godot body was driven to the park
  position. Called from scripts they now use the state-write protocol (sync, write, hand to the worker); the
  adoption pass (inside tick preparation) writes the simulation data directly.
- Measured: linear ≤ 6.1e-8, angular ≤ 7.1e-4 (adopt 4.7e-5). The remaining angular error with coupling is Godot's:
  its integrator has no gyroscopic term, so a tumbling asymmetric body doesn't conserve angular momentum even alone
  (~1e-3 over a second here).

### D55. Static geometry of MuJoCo models
Geoms on an MJCF's worldbody (a table, a fixed obstacle) belong to MuJoCo's world body. Godot didn't see them:
proxies were built for bodies 1 and up only, and massless mirrors (welded to the world) never collide with world
geoms in MuJoCo. So Godot bodies fell through them and raycasts passed through (`tests/static_mujoco`).
- Each instance's world geoms now get one kinematic proxy at the origin; raycasts report the instance node; its
  shapes follow a moved welded instance.
- Shared Godot static geometry moved from the world body to its own jointless body `__static` (still welded to the
  world, so mirrors ignore it as before). Coupling spares exclude `__static` instead of the world body, so a coupled
  body collides in MuJoCo with the models' static geoms (Godot doesn't, through the proxy exceptions). A body near
  static geometry alone isn't coupled: static geometry has infinite mass, which Godot resolves exactly.
- Contact reports find the Godot body through `geom_static` first, whatever MuJoCo body the geom is on.

### D56. Godot's bounce in MuJoCo contacts
`PhysicsMaterial.bounce` (Godot's restitution) had no effect on contacts MuJoCo resolves; they were always MuJoCo's
default, critically damped. Now Godot-side geoms with bounce > 0 (shared statics, mirrors compiled in, adopted and
coupled spares) get contact priority 1 (their parameters and friction win, as Godot's material would) and a damping
ratio from a table measured in MuJoCo 4.0.1: the rebound ratio (e²) depends on the damping ratio and hardly on mass,
drop height or timestep. The simple spring formula is off by up to 30%, and below a damping ratio of 0.15 MuJoCo's
contact turns erratic and creates energy (0.05: a ball rebounds 4.6 times higher than it fell), so restitution is
capped at ~0.68 (rebound 0.46), with a warning.
- **Coupling had to carry the contact's compression.** The spare restarts each tick from the Godot body, and Godot
  integrated the body over the tick with the final velocity only, so the compression MuJoCo built up (its stored
  elastic energy) was lost: a coupled ball barely bounced. Now, after a contact, the body is placed so that Godot's
  own step lands it on the spare's end pose (using Godot's step, 16.7 ms, not MuJoCo's 8 or 9 substeps); the spare
  feels the body's gravity and gravity's impulse is taken out of what goes back to Godot; the torque impulse is
  computed from the body's state after the placement, so angular momentum stays exact. Threaded, the placement is
  skipped (Godot has already stepped).
- Measured (`tests/restitution`, drop from 1 m, rebound/drop for bounce 0.3/0.5/0.65/0.9): MuJoCo ball on a Godot
  floor 0.08/0.23/0.38/0.44, Godot ball on a MuJoCo slab (coupled) 0.08/0.22/0.41/0.43, Godot alone
  0.09/0.25/0.43/0.82.

### D57. Failing instances are left out
All instances compile as one MuJoCo model, so one that MuJoCo rejects (the flex elasticity / implicit integrator
case of D50) used to take the whole `World3D` down. Now, when the combined compile fails, the compile worker
compiles each instance's spec on its own with the world's options; those that fail by themselves are left out
(their error is reported with the instance name, plus the integrator hint when it applies) and the rest is compiled
again right away. An instance stays out until its model, its overrides or the world's options change. If every
instance compiles on its own (a conflict between them), the whole compile fails as before. `tests/isolation`: a
Panda keeps running next to a soft body left out under the implicit integrator; switching the world to Euler brings
the soft body back.

### D58. Scale benchmark
`tests/scale`: 8 Pandas and 2 Go2s under PD control, 300 Godot balls spawned over the first second (5 per tick),
default settings. World tick (median / p95 / max): 2.0 / 3.2 / 6.8 ms unthreaded, 1.7 / 3.1 / 6.5 ms threaded (main
thread); 3 background recompiles as the mirror pool runs out (300 balls, 16 sphere spares: each recompile compiles
the current mirrors exactly); 11 couplings; everything finite, the Go2s standing. The runner checks median < 5 ms and
p95 < 10 ms. The coupling proximity check (every uncoupled rigid mirror against every robot body's bounding sphere,
36 000 sphere tests per tick here) is included and doesn't need a spatial index at this size.

### D59. Kinematics and dynamics queries
On handles and instances, in the instance's dofs (the order of `get_qvel`) and Godot's world frame (MuJoCo's), reading
the stepping state inside a `MujocoController` (thread-safe controllers included): `MujocoBody.get_jacobian(point)`
(default: the center of mass) and `MujocoSite.get_jacobian()` return `linear` and `angular` 3 × n row-major arrays;
`MujocoModel3D.get_mass_matrix()` (n × n, from `mj_fullM`), `get_bias_forces()` (`qfrc_bias`),
`inverse_dynamics(qacc)` (`mj_inverse` on scratch data, one per thread, so the simulation is untouched; contacts and
constraints included, as in MuJoCo), `set_generalized_forces(tau)` (`qfrc_applied`, for the rest of the tick like
`apply_force`; logged for threaded stepping) and `get_center_of_mass()`. `tests/dynamics`: Jacobians match finite
differences (3.5e-4, limited by single-precision transforms), `inverse_dynamics(a) − inverse_dynamics(0) = M a` on the
arm joints (9e-16; the fingers' equality constraint is acceleration-dependent, as MuJoCo's soft constraints are), a
computed-torque controller makes an unactuated double pendulum track a trajectory to 2.6e-4 rad, damped
least-squares IK on the Panda's position servos reaches a target to 6 mm.

### D60. Equality constraints
`instance.equality(name)` (`MujocoEquality`) for a model's equalities: `active` (`eq_active`, a state write),
`data` (`eq_data`), `type`. `world.add_weld(a, b)` / `add_connect(a, b)` add equalities between bodies of different
instances (or a body and the world, with a null body), which a single MJCF can't express; they're inactive, kept
across recompiles and added after the instances are attached (one background recompile; the handle is valid
after it). `activate()` first sets the target to the bodies' current relative pose. Found by residual search (the
constraint rows of `efc_pos` must be zero for the current pose) and a hold test: the relative pose is body 2's pose in
body 1's frame, and the anchor must be at body 1's origin (expressed in body 2's frame, with zero relative position);
anchored at body 2's origin (MuJoCo's default), a weld to a distant body, such as the world, sags along the lever and
lets the body fall. `tests/dynamics`: an MJCF weld holds a crate to 0.4 mm and releases it; a world weld between the
Panda's hand and a separate box carries the box through a swing to 0.5 mm. *Corrected by D63:* the right anchor is
the lighter body's center of mass, not body 1's origin.

### D61. Coupled bodies pushed through the floor
Reported: some balls spawned in the demo fell through the floor. `tests/floor_escape` reproduces the demo (a 14 × 0.2 ×
8 floor, a Panda, a Go2, balls thrown at 9 m/s or lobbed at the Go2). Three causes:
- **The demo ran Godot's old physics engine.** Godot 4.6+ makes Jolt the default by writing
  `3d/physics_engine="Jolt Physics"` into new projects; a `project.godot` without the line (the demo and test projects
  were written by hand) gets `DEFAULT`, which measured identical to `GodotPhysics3D` (59 and 57 of 149 balls through
  a 0.2 m floor with no robots, the same counts) while Jolt lost none. The demo now sets
  Jolt, and its thrown balls use continuous collision detection.
- **A coupled spare didn't see the floor.** Shared static geometry was excluded from coupling spares, so a foot or link
  pressing a ball against the floor pushed it freely in MuJoCo, sent a large impulse back, and the contact placement
  (D56) put the ball inside the floor. Spares now collide with shared statics in MuJoCo, so the sandwich resolves and
  the robot feels the floor's resistance; the impulse the statics give the spare is accumulated after every substep
  (when MuJoCo's contacts and forces belong to the same step) and taken out of what goes back to Godot, which resolves
  the body against its floor itself.
- **Resting coupled bodies were moved every tick.** With the floor in MuJoCo, a resting spare's net impulse is
  numerical noise, which passed the threshold, so the placement step moved the body every tick and Godot lost its floor
  contact. Impulses and placement now happen only when the spare touched a MuJoCo body or MuJoCo static geom.
Measured with Jolt: no ball through the floor in 12 runs of 149 (both throwing styles, several seeds, 0.2 m floor
without CCD).

### D62. Class reference in the editor
Every registered class, method, property, signal and constant has a description in `doc_classes/*.xml`, Godot's own
class-reference format, compiled into the editor library with godot-cpp's `target_doc_sources` so it appears in the
editor's help like built-in classes. The skeletons come from `--doctool --gdextension-docs`, which keeps existing text
when re-run after API changes; `tools/check_docs.py` (run by `tools/ci.sh`) fails on anything undocumented. The
release library leaves the docs out: exported games have no editor. Internal classes (`MujocoServer`, the editor
plugins) aren't exposed to users and have no page.

### D63. Scene-level conveniences: name dropdowns, attachment contacts, MujocoWeld3D
Making the integration feel like Godot rather than MuJoCo behind a node:
- **Name dropdowns.** `MujocoAttachment3D.body` / `site` and `MujocoModel3D.keyframe` list the model's names
  (`PROPERTY_HINT_ENUM_SUGGESTION`, so a name can still be typed before the model is set), refreshed when the model
  changes. A typo used to fail only at compile time, with an error in the output.
- **Contact signals on attachments.** `MujocoAttachment3D.contact_monitor` forwards the followed body's
  `contact_started` / `contact_ended`, so contacts can be wired in the Node dock like `RigidBody3D.body_entered`;
  handles aren't nodes, so their signals could only be connected from code. `get_body_handle()` / `get_site_handle()`
  return the handles. The link is re-checked at each compile, because an instance's handle cache is cleared when its
  model changes.
- **`MujocoWeld3D`.** A weld or connect between two bodies placed in the scene, like a `Joint3D`: `node_a` / `node_b`
  are a `MujocoAttachment3D` following a body or a `MujocoModel3D` (root body or `body_a` / `body_b`), empty means
  the world, and `active` toggles it. It's a world equality (D60) created at `READY`, so a weld in the scene at startup
  is part of the first compile; it activates as soon as the compiled handle is valid and holds the layout's relative
  pose. Godot bodies can't be welded (adoption slots are pool bodies); grasping them is adoption's job.
- **Equality state survives recompiles.** `eq_active` (in `mjData`) and `eq_data` (in `mjModel`, rewritten by
  `activate()`) were reset by every recompile, so spawning anything dropped a held object. They're now carried over
  by world name, like joint state.
- **Weld anchor corrected (D60 was wrong).** D60 anchored the hold point at body 1's origin. That only held in its test
  because the box sat 12 cm from the hand at the hand's orientation. MuJoCo's weld has a stiff position part at one
  point and a much softer orientation part, so a body hangs on whatever lever separates it from that point. Measured
  in plain MuJoCo with differently oriented bodies 0.6 m apart: point at the free body, 0.4 mm of drift over 2 s; at
  the other body, 0.65 m. The point is now the lighter body's center of mass (the world counts as infinitely heavy),
  which takes the held body's weight directly in either order. Data layout, from a residual search: weld `[0:3]`
  point in body 2's frame, `[3:6]` point in body 1's frame, `[6:10]` q1⁻¹q2; connect `[0:3]` in body 1, `[3:6]` in
  body 2.
- **Not done: a Debug-menu entry for MuJoCo debug draw.** Dropped at the user's request; `MujocoWorld.debug_draw`
  stays the way to turn it on.
`tests/scene_nodes` (threaded too): dropdowns list the Panda's bodies and keyframes; a `MujocoWeld3D` holds a box
0.6 m from the hand, rotated relative to it, while the arm swings 0.8 rad (1.1 mm) and through a background recompile;
an attachment on `link6` reports a dropped box arriving and leaving; deactivating lets the box fall.

### D64. Shapes MuJoCo couldn't represent exactly
- **Triangle meshes become convex prisms.** A `ConcavePolygonShape3D` on a static (or mirrored kinematic) body was
  skipped with a warning, so robots fell through imported level geometry. MuJoCo collides any mesh as its convex
  hull, and Godot's V-HACD runs only through scene nodes on the main thread, takes seconds on a level mesh and bloats
  thin geometry. Instead, triangles are grouped by plane (normal and offset to 1e-4), neighbouring coplanar polygons
  are merged while their union stays convex (the union's hull adds no area), and each polygon is extruded 10 cm
  behind its face into a prism mesh geom. The surface is exact. Measured in MuJoCo: 7200 unmerged prisms compile in
  0.08 s but cost 86 µs per step (MuJoCo updates every geom every step), hence the merge: a 1800-triangle floor
  becomes 7 pieces, a trimesh box 6. Godot winds front faces clockwise, so the normal is (p2-p0)x(p1-p0); the first
  attempt used the other order and every surface came out 10 cm high. Results are cached per face data and basis.
  More than 4000 pieces from one shape gives a warning (step cost); `share_radius` or decomposition are the remedies.
- **Runtime-spawned mirrors get exact shapes.** A body mirrored from the pool keeps the pool's primitive or bounding
  box (or nothing, for trimeshes) only until a background recompile compiles its exact shapes, scheduled as soon as
  the pool approximates. Bodies with primitive shapes still never recompile.
- **Coupled bodies get exact shapes.** Reaction coupling (D53) gave every dynamic body near a robot one fitted
  primitive. A body whose shapes aren't a single primitive now gets an exact coupling slot, like `"exact"`
  adoption: a free spare with its real shapes, compiled once per set of shapes (one background recompile; the fitted
  primitive stands in until then), reused by every body with the same shapes.
- **Race in threaded coupling fixed.** The stepping worker read `coupled` (to accumulate static impulses, D61) while
  the main thread could uncouple a body, as happens immediately when a coupled body is freed; at quit this crashed
  in 5 of 6 threaded runs of the new test. The worker now accumulates into its own list, built before the step and
  folded into `coupled` after it on the main thread: 0 crashes in 8 runs.
`tests/shapes` (threaded too): MuJoCo boxes rest on a trimesh floor, a trimesh step and a runtime-spawned trimesh
platform within 0.3 mm of the true height; MuJoCo balls dropped on the thin end of a convex wedge (a runtime-spawned
`AnimatableBody3D`, and a coupled `RigidBody3D`) roll down the slope to the floor, which a bounding box or fitted box
would have held up.

### D65. Contact parameters of Godot bodies (§6.4, §7.3, §7.5)
Godot bodies entered MuJoCo with only the material's sliding friction and its bounce (D56). Torsional and
rolling friction stayed at MuJoCo's defaults with `condim` 3, so they were off, and nothing could change that.
**Resolution:** optional metadata on the body (`CollisionObject3D`), read by one helper
(`src/mujoco_contact_params.*`) on every path into MuJoCo: shared statics and compiled mirrors (spec geoms), pool
mirrors, adoption, the adoption carry across recompiles, and coupling (`mjModel` writes):
- `mujoco_friction`: float (sliding) or `Vector3` (sliding, torsional, rolling); replaces the material's friction;
- `mujoco_condim`: 1, 3, 4 or 6;
- `mujoco_priority`: int; without it, the bounce rule (D56) sets 1 for bouncy bodies and 0 otherwise;
- `mujoco_solref`: `Vector2`; replaces the bounce mapping;
- `mujoco_solimp`: `Vector3` or 3 or 5 numbers;
- `mujoco_margin`, `mujoco_gap`: floats >= 0.

Metadata, like `mujoco_adoption` (§7.5), keeps plain Godot bodies free of addon types. Without metadata the
result is identical to before. Runtime writes set every contact field of a spare (friction, `condim`, priority,
`solref`, `solimp`, margin, gap), so a reused spare carries nothing over from its last body. The adoption carry no
longer stores friction; it re-reads the body on restore, so metadata changed meanwhile is picked up. Metadata
with a wrong type or value is ignored with one warning per body and key.
MuJoCo combines the two geoms of a contact: with equal priority, the larger `condim` and the larger value of each
friction component; otherwise the higher-priority geom's parameters. So torsional or rolling friction on either the
Godot body or the robot's geom applies to their contacts.
`tests/contact_meta` runs each path with and without metadata. The ball's own geom has `condim` 3, so any torsional
or rolling friction comes from the Godot body. After 1 s with / without metadata, the fraction of motion left is:
shared floor rolling 0.001 / 0.999 and spinning 0.000 / 1.000; a runtime-added `AnimatableBody3D` (pool mirror)
rolling 0.001 / 0.999; a coupled Godot ball spinning on a MuJoCo slab 0.000 / 1.000; an adopted one 0.000 / 0.960.
A bouncy floor (priority 1) with metadata leaves 0.002, and invalid metadata behaves like none (0.999) with
warnings. Adopted bodies are frozen, so their spin is measured from their physics-server transform; an earlier
version of the test estimated spin from node orientation and read 4× the real rate.

### D66. Planes and height fields of models in Godot physics (§7.2)
Proxies skipped plane and height-field geoms ("planes and height fields only occur in shared geometry"), which
stopped being true with D55: a Menagerie `scene.xml` floor or an MJCF terrain held MuJoCo bodies while Godot bodies
fell through it and raycasts missed it.
- **Planes** become `WorldBoundaryShape3D`s. MuJoCo collides planes as infinite whatever their `size` (the size only
  sets how they're drawn), so a model's floor is an infinite floor for Godot bodies too, at the instance's height.
  Models that should not have one turn its collision off, as the demo does for the humanoid's floor
  (`geom/floor/contype` and `conaffinity` overrides).
- **Height fields** become triangle meshes of their top surface (two triangles per cell, split along the
  (row, col)-(row+1, col+1) diagonal), from `hfield_faces()`, shared with the visuals and debug draw. A
  `HeightMapShape3D` has unit spacing and needs a non-uniform scale for MuJoCo's cell size, which the engines
  don't handle alike.
- **Static proxy bodies:** a proxy holding a plane or a height field is `BODY_MODE_STATIC`. MuJoCo only allows
  them on static bodies (which move only when a welded instance is teleported), and the engines restrict world
  boundaries and triangle meshes on moving bodies.
`tests/features --case=floor` (Godot Physics and Jolt): a Godot ball rests on an MJCF plane at 0.5 m and on a
height-field plateau at 1.3 m, and a Godot raycast hits the plateau at 1.300 m reporting the instance. Godot
Physics allows 0.01 m of penetration by default, and Jolt rests spheres 0.02 m into any Godot triangle mesh
(measured with a plain `ConcavePolygonShape3D` of the same plateau), so the balls rest that much lower.

### D67. Deforming visuals and flex proxies (§7.2, §8)
D50 left flexes, tendons and skins undrawn and flexes invisible to Godot physics; height fields weren't drawn either.
- **Height fields** are drawn as indexed grid meshes (normals from central differences, UVs over the grid), cached
  on the model like mesh assets.
- **Flexes, spatial tendons and skins** are one internal `MeshInstance3D` each, top-level at the origin, whose
  `ArrayMesh` is rebuilt every tick from `mjData` in world coordinates: flexes from `flexvert_xpos` (dim 2: the
  elements, both-sided; dim 3: the boundary shell; dim 1: tubes of `flex_radius` along the elements), tendons as
  tubes of `tendon_width` between `wrap_xpos` points (pulleys split branches; fixed tendons have no path and
  aren't drawn), skins blended from their bones as MuJoCo's `mjv_updateSkin` does (bind pose inverse, then the
  body's pose, weighted, inflated along vertex normals). Colors and materials come from `flex_rgba` /
  `tendon_rgba` / `skin_rgba` or the material; groups and zero alpha hide them as for geoms.
- **Ownership:** a flex belongs to the instance owning its vertex (or node) bodies, a tendon to the owner of its
  sites or wrapping geoms, a skin to the owner of its bones. Unnamed elements work; these items are rebuilt on
  every compile because world ids change.
- **Flex proxies:** each flex that collides (`contype` or `conaffinity`) gets a kinematic proxy with its surface
  as a triangle mesh (cloth both-sided), replaced every tick with `shape_set_data`. Godot bodies collide with a
  moving, infinitely heavy surface; queries report the instance. Coupled bodies have collision exceptions with every
  proxy, as before, and meet the flex in MuJoCo.
- **Cost:** rebuilding the meshes is linear in vertices and wasn't measured separately. The proxy's triangle
  mesh is also rebuilt by the physics engine every tick, likely the larger cost for big flexes;
  `proxies = false` or `contype = 0` on the flex avoids it.
`tests/features --case=visuals` (Godot Physics and Jolt, threaded too): the cloth's mesh falls from 0.57 m to
0.005 m and lies flat; a Godot raycast hits the cloth at 0.005 m and reports its instance; a skin bound to a
hanging bob is drawn around it; the rope tendon is drawn between its sites; the height field's mesh has its 3 x 3
vertices.

### D68. Mocap bodies of models
Mocap bodies (`mocap="true"`) are MuJoCo's kinematic targets for teleoperation and IK, and couldn't be moved:
`MujocoBody.global_transform` was writable only for free bodies.
- **Writes:** for a mocap body it writes `mocap_pos` / `mocap_quat` and runs `forward()`, so the body (and
  anything welded to it) is at the new pose immediately; inside a controller it writes the stepping data. In
  threaded mode the write goes through `begin_state_write()` like other state writes. `MujocoBody.mocap` tells
  which bodies are mocap.
- **Recompiles:** the poses of an instance's mocap bodies are carried over, like `qpos`, so a target driven from a
  script doesn't jump back to its initial pose when a background recompile swaps in. `save_state` already
  included them (`mjSTATE_INTEGRATION`).
`tests/features --case=mocap` (threaded and Jolt too): a write puts the body at the goal pose immediately (error 0),
it stays there, its proxy follows (a Godot ray hits its top at 2.100 m), and it keeps the pose through a recompile.

### D69. Tendon handle, and actuator forces per output
- **`MujocoTendon`** (`MujocoModel3D.tendon(name)`): `length`, `velocity`, `limited`, `limits`,
  `actuator_force` (gear times the force of each actuator with this tendon as transmission, summed),
  `limit_force` (the tendon limit's constraint force, from `efc_force`) and `get_path()`. Unnamed tendons have
  no handle, as for other elements.
- **Bug fixed:** MuJoCo 4 indexes `actuator_force`, `actuator_gear` and the other transmission arrays by force
  output, not by actuator: an SO3 transmission has three outputs and shifts every later actuator.
  `MujocoActuator.force` read `actuator_force[id]`, wrong for any actuator after an SO3 one; it now reads
  `actuator_force[actuator_outadr[id]]` (the first output for SO3).
`tests/features --case=tendon` (threaded too): a slider hangs from a spatial tendon at its 0.6 m limit; the length
equals the distance between its sites to 1e-6, the limit force is 11.8 N (weight plus the motor), a motor with gear
2 and control 1 gives 2.0 N along the tendon, and the path has its 2 points.

### D70. Exact ray queries (§5.5)
Godot's raycasts hit the proxies, which approximate meshes by convex hulls and know nothing of `geom_group`.
`MujocoWorld.cast_ray(from, to, include_static, exclude, groups)` wraps `mj_ray` on the latest state: position,
normal, distance, and the collider (instance, or the Godot body behind shared static geometry, a mirror, an adopted
or a coupled body), with body and geom handles for an instance's named elements. Like MuJoCo, it skips geoms with
zero alpha, a documented MuJoCo rule. `tests/features --case=ray` (threaded and Jolt too): hits the box top at
0.200 m with its body and geom handles and an upward normal; excluding the box reaches the floor (no body
handle, the model's static geom); without static geoms nothing; a short ray nothing; a shared Godot box reports its
`StaticBody3D`; a transparent geom is skipped.

### D71. Debug draw of meshes, height fields and joint limits (§5.5, §9.1)
D41 drew meshes and height fields as their bounding boxes and left out limit arcs.
- **Meshes** are drawn as their unique edges: collision meshes as their convex hull from `mesh_graph` (the shape
  MuJoCo collides with), visual meshes as their faces. The edge lists are cached per mesh until the next compile.
- **Height fields** as a grid through every vertex along at most about 48 rows and 48 columns.
- **Joint limits** with `DEBUG_JOINT_AXES`: for a limited hinge, an arc of radius 5 cm from the lower to the upper
  limit with spokes at both ends and a white spoke at the current angle (the reference direction is fixed in the
  child body, so the arc stays put while the joint moves); for a limited slide, the travel along the axis with end
  ticks and a tick at the current position.
`tests/features --case=debug`: a tetrahedron draws its 6 hull edges (its bounding box would be 12), a 3 x 3 height
field 12 segments, a hinge with a ±90° range and a slide 21 lines.

### D72. Geom poses written at runtime were ignored for geoms compiled at their body's frame
Seen in the demo as Panda fingers sinking several millimetres into a held 3 cm cube, while MuJoCo's contacts were
under 1.1 mm deep. Debug draw showed the adopted spare (green) rotated against the rendered box.
- **Cause:** MuJoCo flags geoms that coincide with their body's frame at compile time (`geom_sameframe`) and then
  takes their pose from the body, skipping `geom_pos` / `geom_quat`. Pool spares are compiled with their geom at
  the body origin, and adoption and coupling place the geom inside the spare at runtime (`place_slot_geom`):
  relative to the spare, whose frame is the Godot body's principal frame `P`. With the flag still set the geom took
  the spare's frame, rotated by `P` from the Godot body. For a cube `P` is arbitrary (isotropic inertia), and here
  it was 45° about the grip axis; boxes whose principal axes are their own axes weren't affected.
- **Fix:** every runtime write of a local pose clears the flag: spare geoms (adoption, coupling, the adoption
  carry across recompiles), static geoms and sites of a moved welded instance, `site/<name>/pos` and `quat`
  overrides; `set_free_body_mass` sets `body_sameframe` from the inertial frame it writes. Only the spare case
  was shown to be wrong; the others are the same rule applied where poses are written.
`tests/features --case=frames` (threaded too): rays at the spares' geom group find MuJoCo's surface of an adopted
rotated cube within 1e-7 m of the Godot box's faces (2.0 cm off without the fix) and of a 0.1 x 0.2 x 0.3 box;
a moved instance's static slab is hit at its new height. In the grasp cycle the rendered overlap of fingertip and
box fell from 2.4 to 4.6 mm to 0.3 to 1.0 mm, the contact depth.
- **Exposed: threaded coupling lost impulses at a recompile.** With the L-shaped body's geoms now where they
  belong, its contact in `tests/momentum` coincided with the background recompile that swaps in its exact
  coupling slot. Threaded, the finished step's coupling impulses are applied at the next tick, which ran on the
  new model after `_uncouple_all()`: they were dropped, and momentum was off by 13 to 49 % depending on when the
  compile finished. The swap now applies them before uncoupling (`_couple_end`): linear error 6e-8 in every run.
- **`tests/momentum` couple mode** measured at tick 42, 16 ticks after the contact, where Godot's integration
  of the freely spinning body (no gyroscopic terms) had added about 1.2e-3 of angular error, more than before
  because the correct geometry spins it a little faster. It now measures two ticks after the box's velocity stops
  changing: angular error 1.5e-4 (threaded 2.6e-4), growing about 7e-5 per tick afterwards.

### D73. Debug draw of flexes
Each flex vertex (or node) is its own MuJoCo body, with three slide joints when it moves freely. With joint axes
on, debug draw put a cross on every cloth vertex, and the jelly's joints floated in the air: a slide joint's
anchor stays where the vertex started (MuJoCo's `xanchor` doesn't follow the joint's own translation).
- **Flex vertex and node bodies are skipped** by the per-body drawings (body frames, centers of mass) and their
  joints by the joint axes and limits.
- **Flexes draw as their edges** (`flex_edge`, local vertex ids, from `flexvert_xpos`), with the collision color
  when the flex collides and the geom color otherwise, under the same flags as geoms.
`tests/features --case=debug`: a pinned 3 x 3 and a free 2 x 2 cloth with collision geoms, joint axes and body
frames on draw 21 lines, their 16 + 5 edges (the old drawing gave 24 lines of joints and frames and no edges).

### D74. Godot bodies against flexes: coupling
Thrown Godot balls went through the demo's cloth while pushing it. Coupling (D53) only looked near bodies with
collision geoms, and flex vertex bodies have none, so a ball near a cloth was only mirrored: MuJoCo saw it as
immovable and the cloth gave way, Godot saw the cloth's proxy as immovable but the proxy followed the yielding cloth.
- **Coupling near flexes:** every flex that collides adds its vertices' bounding sphere (plus its radius) to the
  spheres that decide coupling. A coupled ball meets the flex in MuJoCo with its own mass.
- **Flex contacts count as touched:** a contact whose other side is a flex (`geom` -1, `flex` >= 0) marks the
  spare as touched, so its impulse goes back to Godot.
- **Threaded coupling against a flex places the body where the spare ended.** The impulse arrives a tick late,
  after Godot moved the body freely for that tick, so against a yielding surface the body ran a tick deeper every
  tick and broke through. When the spare touched a flex, the body is now put at the spare's end pose (both
  describe the same moment), and the torque impulse keeps its angular momentum about the origin at its value
  before the move plus dL (moving a body changes c x p, which no impulse caused). Only for flex contacts: done
  for every contact, it overrode Godot's own contacts of the tick, and a coupled wedge resting on a Godot floor
  was disturbed in 2 of 3 threaded runs of `tests/shapes`.
- **Fast balls can still tear through**, as in MuJoCo itself: the same 0.3 kg, 9 cm ball thrown at 9 m/s goes
  through the demo cloth with soft edges (`solref` 0.03) in standalone MuJoCo too, reaching the same depth as
  the coupled Godot ball. The demo's hammock now uses `solref` 0.015: 7 of 10 throws at 9 m/s from different
  directions are caught (1 of 10 before), and it still sags about 0.1 m under a ball.
`tests/features --case=cloth` (threaded too): a Godot ball dropped from 1.5 m and one thrown at 6 m/s rest in a
pinned cloth at 0.69 m; before, both ended on the floor.
- **Demo coupling pool:** with throws at the cloth coupling too, the demo's default pool (4 sphere spares) ran
  out while ball-rain balls lay around the Go2; a ball arriving then is a massless mirror to MuJoCo (immovable)
  and, in one deterministic run, knocked the Go2 over. The demo's world now has 24 sphere and 8 box coupling
  spares; the pool warning is gone and the Go2 stands.


### D75. Editor: compile problems on the node, models dropped into the viewport
- **Configuration warnings.** Compile problems went only to the Output panel, mixed with everything else. Each
  instance now keeps the problems of the world's last compile that concern it, shown as the node's configuration
  warning (the icon in the Scene dock): unknown override keys, a missing attachment, a failed parent, an instance
  left out because it doesn't compile with the world's options, and, when the world as a whole doesn't compile,
  MuJoCo's message on every instance. They're collected per binding on the compile worker (the main thread only
  reads them after the job), and per node for instances left out while planning. A node without a model, or
  with a model that doesn't compile, says so too. They're still printed as before.
- **Dropping a model file into the 3D viewport creates a `MujocoModel3D` there**, as Godot does for scenes and
  meshes: on the surface under the pointer (a physics ray), else on the ground plane within 50 m, else 5 m in
  front of the camera; parented as the viewport parents scenes (the selected node's parent, Shift: the selected
  node, Alt: the root); named after the file, or its folder for Menagerie's `scene.xml`; one undoable action that
  selects the new nodes. Several files go side by side.
- **How:** the viewport's drop handling is private and accepts only scenes, meshes, materials, textures and
  audio. The plugin puts a transparent Control under each 3D viewport's own controls (inside its input "surface",
  below the menus). It ignores the mouse except between `NOTIFICATION_DRAG_BEGIN` and `NOTIFICATION_DRAG_END` of
  a drag whose files are all MuJoCo models, so the viewport's own input, and every other drag, are untouched.
  It relies on the viewport's layout (a `SubViewportContainer` and a sibling `Control`); if a Godot version
  changes it, the drop is unavailable (a verbose message) and nothing else breaks.
The editor test drags the Panda's file onto the viewport with Godot's own drag and drop (`force_drag` and a
release over the viewport), and checks the node, its owner, its selection, the world's instance count, undo, and
that a scene drag leaves the overlay off.

### D76. Editor: joint gizmo and body highlight
- **Posing by dragging.** A selected `MujocoModel3D` shows a handle per named hinge and slide joint: on a circle
  around a hinge's axis (with its range as an arc), and on a slide's line of travel (with its range). Dragging
  writes `initial_joint_positions`, as the `pose/<joint>` sliders do: applied at once without recompiling, one
  undo step per drag, Escape or a right click cancels, Ctrl snaps to 5 degrees or 1 cm, limits clamp. A hinge's angle is the
  pointer's angle on the joint's plane, unwrapped, relative to where the drag began (so a drag past +-180 degrees
  keeps going); a slide's is the point of its line nearest the pointer ray. A joint's own motion doesn't move its
  anchor or axis, so the drag geometry stays fixed. Joints of flex vertices are left out (a cloth has hundreds),
  and so are unnamed joints (the pose keys are names).
- **Highlight.** Selecting a body or joint in the inspector's body tree tints that body (a translucent overlay of
  its visual meshes, seen through the rest of the robot; its geoms' wireframe when the node has no generated
  visuals) and draws the joint in another color, also when the node isn't selected. Clicking a body of the
  selected node in the viewport (MuJoCo's `mj_ray` against all its geoms) highlights it and selects its row; the
  click goes on to the viewport, so selection works as before, and clicks on handles are left to them.
- **Picking the node.** The generated visuals are internal nodes without gizmos, so clicking a robot in the viewport
  never selected it. The gizmo now adds a collision box per geom (its oriented bounding box, `geom_aabb`), cheap
  enough to rebuild on every pose change, so clicking the robot selects its `MujocoModel3D`.
- The handle circle's radius is a tenth of the model's extent (3 cm to 40 cm).
- **Pose slider ranges were wrong for hinges** (found through the gizmo): with `radians_as_degrees`, Godot's
  slider works in degrees, range included, but the range was given in radians, so the Panda's joint3 slider
  spanned -2.9 to 2.9 degrees instead of -166 to 166. A joint dragged past that showed the clamped end, and
  touching the slider would have set the joint to a few degrees. Hinge limits are now converted to degrees
  (unlimited hinges -180 to 180, beyond allowed). The editor test checks that the open inspector's slider
  follows a drag.
The editor test zooms onto the Panda, drags the handle farthest from the others with mouse events through the
viewport, and checks the joint, the stored pose, the handle's motion and undo; clicks a link and checks the
highlight against `MujocoWorld.cast_ray` along the same camera ray, that the robot stays selected, and that the
inspector's row is selected; and selects a joint row and checks the highlight.

### D77. Downloaded models import as they are (replaces the opt-in of D18)
MuJoCo models are distributed as `.xml` (Menagerie, dm_control, robot vendors), and the old default (only
`.mjcf`, `.xml` behind `import_xml`) made every download start with renaming files or changing a setting and
restarting. The goal: copy a downloaded folder into the project, and the models in it are ready.
- **`.xml` is decided by its root element**, and `import_xml` is on by default (it stays as an opt-out):
  `<mujoco>` is MJCF, `<robot>` is URDF (with URDF's import options), anything else isn't a model.
- **Files that aren't models step aside quietly.** Godot's importers can't decline a file, and a failed import
  is a red error and a broken file in the dock. Instead the importer saves a placeholder for this pass and,
  when the pass is over (`EditorFileSystem.resources_reimported`), sets the file's `.import` to Godot's `skip`
  importer, exactly what the Import dock's "Skip" writes, and refreshes it: it stays a plain text file. One
  Output line lists them with the reason. That covers ROS `package.xml` (every URDF package has one),
  `<mujocoinclude>`, unrelated XML, and **fragments**: `<mujoco>` files that another MJCF file in the same or
  parent folder tree includes and that either don't compile alone (a body using the includer's default class)
  or compile to nothing (no bodies, geoms or flexes: a skybox, a materials file). Files that are included and
  are complete models (Menagerie's `panda.xml`) are imported. A broken model nobody includes still fails
  loudly. `skip` is sticky: to import such a file later, pick an importer in the Import dock.
- **`package://` without configuration.** When no package root contains the package, it's looked for in the
  project, walking up from the URDF: a folder named like the package, a folder of that name next to one, or a
  folder whose `package.xml` names it. That's how robot description packages and their repositories are laid
  out. `package_roots` still adds places, and wins.
- **ASCII STL** is converted to binary at import (MuJoCo reads binary STL only and fails with "number of faces
  should be between 1 and 200000"); many ROS packages ship ASCII STL. A binary STL may also begin with
  "solid", so a file counts as ASCII only if its size doesn't match the binary triangle count.
- **File names that differ only in case** are matched (models made on Windows reference `Link.STL` for
  `link.stl`), for mesh, texture and package paths.
- **Model files already in the project** when the importers appear (the addon just installed, a new project's
  first start, `import_xml` turned on) are known to Godot as plain files (`.xml` is a text-file extension) or
  not at all (`.urdf` had no importer when the directory was scanned), and Godot doesn't look at unchanged
  files again. After the editor's scan, the plugin looks on disk for `.mjcf`, `.urdf` and `.xml` files without
  an `.import`: those Godot lists are reimported, and if any isn't listed, one rescan is started, which imports
  them as new files.
- Not handled: xacro (it needs ROS's macro processor; the docs say to expand it first), and models whose files
  are missing from the download (the Unitree A2 `qrc_map_flat.xml` references a mesh that isn't there; MuJoCo
  itself fails on it the same way).
- The demo's export preset now exports its two scenes and what they use, instead of every resource: with `.xml`
  imported, any model folder dropped into the demo would otherwise go into its `.pck`. The scene filter leaves out
  `.gdextension` files (the exported game then knows no MuJoCo classes), so the preset includes `*.gdextension`.
`tests/run_all.py` "Downloaded models import as they are" builds a fresh project with the Menagerie Panda as
`.xml`, a dm_control-style model with two include fragments, a ROS package (package.xml, `package://` meshes, an
ASCII STL referenced in other case, no package roots), the same URDF as `.xml`, and an unrelated XML file, opens
it in the editor once, and checks each file's importer, that the four models load and simulate, and that no
import error is printed.

### D78. MuJoCo errors are recoverable; divergence is reported
MuJoCo reports fatal errors through its log handler and expects it not to return: the default exits the process.
The old `mju_user_error` handler logged and returned, so MuJoCo continued with corrupted data; an arena overflow
mid-step (`mj_stackAlloc: out of memory`, a too small `arena_size` and a pile of contacts) crashed the engine.
- `src/mj_guard.*`: a process-wide `mju_setLogHandler` handler. An error inside `mj_guard()` copies the message
  and `longjmp`s back to it, as MuJoCo's Python bindings do; elsewhere it's logged as before. Guarded: every
  substep loop (main thread and worker), the forward after it, and main-thread forwards (state writes, moves,
  compiles). `mj_compile` reports through its own handler and isn't affected.
- `longjmp` skips destructors, so guarded blocks hold only plain MuJoCo calls. Controllers are GDScript running
  inside `mj_step` (`mjcb_control`): the callback suspends the guard (`MjGuardSuspend`), so an error raised from
  controller code is logged as before rather than jumping over script frames.
- On an error the world releases adopted bodies, ends coupling, resets the data (`mj_resetData`, then every
  instance's initial state; sim time is kept), emits `MujocoWorld.simulation_error(message)` and halts:
  `is_halted()`, no stepping, `step()` does nothing. `reset()`, `load_state()` or a recompile resume it. Halting
  rather than continuing: the same contacts would overflow again at once. Main-thread forward failures outside a
  tick are reported by the next tick (the editor logs them at once, it doesn't tick). In threaded mode the
  worker's failure is reported by the main thread after joining; the last good state (`d`) is reset.
- Warnings: per tick, the new counts of `mjData.warning` are emitted as `simulation_warning(warning, count)` and
  totalled (`get_warning_count()`, stats `warnings`, monitors MuJoCo/Warnings and MuJoCo/Errors).
  MuJoCo's automatic reset on divergence (bad qpos/qvel/qacc) zeroes the counters before counting itself, so a
  second divergence would look like no change; those three counters are zeroed before each tick, which also
  makes MuJoCo log each divergence, not only the first.
- On divergence MuJoCo resets to `qpos0`, which ignores instance placement and keyframes (robots jump to their
  compile poses, spares out of the park). The world restarts from the initial state instead, the same as after
  an error, and keeps running.
`tests/project/tests/sim_errors.gd`: 50 boxes with a 170 KiB arena overflow MuJoCo's stack when they land (calibrated
with mujoco 4.0.1: 145-195 KiB fail): one `simulation_error`, halted, sim time frozen, qpos equal to the initial
state, `reset()` resumes; the same with threaded stepping; a pendulum given a 1e12 rad/s velocity twice restarts at its
`initial_joint_positions` (0.3, MuJoCo's qpos0 is 0) both times, with two bad-state warnings, not halted.

### D79. Linux arm64, Windows and macOS builds; CI and releases
- `thirdparty/fetch.sh` downloads MuJoCo's official 4.0.1 release for the platform (checksum-verified; macOS: the
  framework from the dmg, headers copied to `include/mujoco`). `CMakeLists.txt` names libraries after Godot's feature
  tags (`godot_mujoco.<platform>.<target>.<arch>`), ships `libmujoco.so` / `mujoco.dll` / `mujoco.framework` next to
  them (rpath `$ORIGIN` / `@loader_path`), and builds macOS universal (arm64 + x86_64, 11.0). Linux arm64 goes in
  `bin/linux_arm64/`: its `libmujoco.so.4.0.1` has the x86_64 one's name.
- Windows uses clang-cl (MSVC ABI). Built with MSVC, the editor failed to import models: godot-cpp registers engine
  classes from an unreferenced `inline static` helper in every class header, MSVC skipped those initializers, and
  Godot reported "Cannot find instance binding callbacks for class 'Control'" and importer virtuals "must be
  overridden". clang-cl initializes them like GCC.
- CI (`.github/workflows/ci.yml`): docs (class reference complete and its RST current, Sphinx with warnings as
  errors); the full suite on Linux x86_64; build plus `tests/run_all.py --smoke` with the official editor on Linux
  arm64, Windows and macOS; then one addon zip with every platform's libraries, attached to the run and published as
  a release for `v*` tags. Libraries travel between jobs as tarballs (artifacts would flatten the framework's
  symlinks). Failure details become annotations (`tools/annotate.py`): the public API serves those, logs need a login.
- Fresh checkouts: Godot aborts at exit after a fresh project's first `--import` pass (Godot's own frames); the runner
  ignores a crash there if the second pass succeeds. The demo's scenes reference the gitignored Menagerie models by
  UID, so `tests/setup_models.sh` seeds their `.import` files with those UIDs; with fresh random UIDs the export left
  the models out.
- The class reference and test runner use the platform's library name; the Windows checkout has the projects' addon
  symlinks as plain files, and the runner replaces them with a copy.
