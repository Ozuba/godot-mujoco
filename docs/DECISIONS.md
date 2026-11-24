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

### D18. `.xml` files that aren't MuJoCo models (§5.1)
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
