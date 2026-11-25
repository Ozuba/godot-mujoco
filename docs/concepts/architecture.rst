Architecture
============

One MuJoCo world per World3D
----------------------------

Every ``World3D`` that contains a ``MujocoModel3D`` gets one MuJoCo world,
created on demand, whether or not the scene has a ``MujocoWorld`` node. The node
is optional: it holds the world's settings (timestep, solver, pools, debug
draw...) and offers world-level calls (``step``, ``save_state``,
``add_weld``...). Without it, the world uses the Project Settings under
``physics/mujoco/``. A second ``MujocoWorld`` in the same ``World3D`` is an
error.

.. image:: ../img/editor_inspector_world.png
   :alt: The inspector of a MujocoWorld node: timestep, integrator, solver, gravity, step mode
   :width: 420

Building the world
------------------

The MuJoCo world is compiled from the scene:

1. An empty root model gets the world settings.
2. Each ``MujocoModel3D`` contributes a copy of its model, with its overrides
   applied, attached at its transform under a name prefix (its node path, like
   ``Arm/``), rotated by ``up_axis``. Instances under ``MujocoAttachment3D`` s are
   attached to their attachment's body.
3. Shared static geometry, mirrors, world-level constraints and the spare
   bodies for mirrors, coupling and adoption are added.
4. MuJoCo compiles it. Instances that existed before keep their state; new ones
   start from their keyframe and ``initial_joint_positions``.

Each instance's arrays (``get_qpos()`` and friends) keep the layout of its own
model, as if MuJoCo had loaded it alone, so code written against a model doesn't
depend on what else is in the scene.

What triggers a recompile
-------------------------

.. list-table::
   :header-rows: 1
   :widths: 55 45

   * - Change
     - Handling
   * - Instance added or removed; ``model`` or ``up_axis`` changed; a model
       edited; a structural override; a shared static body added, removed or
       moved
     - background recompile, keeping the state of everything that still exists
   * - Numeric override or handle write (friction, mass, damping, gains,
       ranges...); world settings
     - written to MuJoCo directly, no recompile
   * - Fixed-base instance moved
     - its root bodies move directly, no recompile
   * - Godot body spawned near robots
     - takes spare bodies from a pool, no recompile (a convex shape gets its
       exact shape after one background recompile)

Recompiles run on a worker thread while the old world keeps simulating, and the
new world is swapped in at the start of the first tick after it's ready: changes
take effect a few ticks late, with no frame hitch. The first compile, the
editor, ``MANUAL`` stepping and ``background_recompile = false`` compile
synchronously.

One physics tick
----------------

The world steps on ``SceneTree.physics_frame``, which Godot emits before any
node's ``_physics_process``, and Godot's physics server steps after the scene's
physics callbacks. Within a tick:

1. Swap in a finished recompile, if any.
2. Adopt and release Godot bodies near robots.
3. Read inputs from Godot: mirror poses and velocities, coupled bodies' state,
   controls, forces and handle writes.
4. Run ``floor(accumulated time / timestep)`` MuJoCo substeps, keeping the
   remainder for the next tick (8, 8, 9 substeps at 60 Hz).
   ``MujocoController._substep`` runs inside each substep. Mirror poses are
   extrapolated across the substeps so they don't trail by a tick.
5. Write back: attachments, visuals and adopted bodies get their transforms
   (with physics interpolation for rendering), proxies are moved, coupled
   bodies get their impulses, sensors and contacts are refreshed.
6. Emit ``stepped``.
7. Godot's physics server steps, with Godot bodies reacting to the proxies.

Godot bodies react to robots in the same tick; MuJoCo sees Godot bodies one tick
late.

Threading
---------

With ``threaded = false`` (default), MuJoCo steps on the physics thread. With
``threaded = true``, MuJoCo steps tick N+1 on a worker thread while the engine
continues, and write-back uses the previous results: one more tick of latency,
in exchange for running MuJoCo in parallel with rendering and scripts. The
worker never touches the scene tree or the physics server.

Handles may be used on the main thread, the physics thread and inside
``MujocoController._substep``; other threads must not use them.

Determinism
-----------

A world without mirrors, proxies or adoption is deterministic for identical
inputs. With interaction, determinism also depends on Godot's physics engine,
which is best-effort. ``background_recompile = false`` removes the timing of
recompiles from the picture.

In the editor
-------------

The world compiles in the editor but never steps: robots, attachments and visuals
show the initial state (keyframe and ``initial_joint_positions``), so scenes can
be laid out without running. Recompiles are debounced while you edit, handles are
read-only, and nothing generated at runtime (proxies, internal visuals) is saved
into scenes.
