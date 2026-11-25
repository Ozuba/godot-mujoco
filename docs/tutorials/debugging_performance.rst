Debugging and performance
=========================

Debug draw
----------

``MujocoWorld.debug_draw`` draws what MuJoCo sees, in the editor and at runtime.
It's a set of flags (a checkbox list in the inspector):

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Flag
     - Draws
   * - Geoms
     - every geom (light blue)
   * - Collision Geoms
     - geoms that can collide: robot collision geoms, shared static geometry and
       mirrors (orange)
   * - Contacts
     - contact points and normals
   * - Contact Forces
     - contact forces as arrows (1 cm per newton)
   * - Centers of Mass, Body Frames, Joint Axes, Sites
     - the corresponding frames and markers
   * - Interaction Volumes
     - the adoption volumes around robots
   * - Adopted Bodies
     - Godot bodies MuJoCo currently simulates (green)

.. figure:: ../img/debug_draw.png
   :alt: Debug draw: collision geoms, contacts, forces and adopted bodies over the pick-and-place station

   Collision geoms, contacts, contact forces and adopted bodies over the
   pick-and-place station (press F1 in the showcase).

Dragging things with the mouse
------------------------------

Add a ``MujocoPerturber`` node anywhere in the scene. At runtime, **Ctrl + left
drag** pulls any MuJoCo body, or any Godot rigid body, toward the cursor with a
critically damped spring, as in MuJoCo's own viewer; the mouse wheel moves the
drag plane. The modifier, button, spring frequency and force limit are
properties, and ``grab_at`` / ``drag_to`` / ``release`` drive it from code.

Monitors and statistics
-----------------------

The editor's **Debugger > Monitors** tab has a **MuJoCo** group while the game
runs: tick, step and sync time, contacts, instances, mirrors, proxies, adopted
and coupled bodies, recompiles and solver iterations.

``MujocoWorld.get_stats()`` returns the same values and more as a dictionary,
for example ``tick_time_usec``, ``step_time_usec``, ``contacts``,
``recompiles``, ``compiling`` and ``last_error``.

Reproducing a scene in MuJoCo's viewer
--------------------------------------

``world.save_mjcf("user://world.xml")`` writes the whole compiled world, every
instance plus shared Godot geometry and mirrors, with the model files next to
it. Open it in MuJoCo's ``simulate`` viewer to check whether a behaviour comes
from MuJoCo or from the integration.

``save_state()`` / ``load_state()`` snapshot the full physics state, for
resets, rewinding and determinism tests.

Compile errors
--------------

If the world doesn't compile, ``MujocoWorld`` emits ``compile_failed(message)``
with MuJoCo's error and the instance or override involved, and the previous
world keeps running. An instance that fails on its own is left out with its
error, and the rest of the world keeps simulating.

Performance
-----------

MuJoCo's cost dominates; the integration's own work (sync, mirrors, coupling) is
typically well under 0.1 ms per tick. What helps, roughly in order:

- **Threaded stepping.** ``MujocoWorld.threaded = true`` steps MuJoCo on a
  worker thread in parallel with the rest of the frame (rendering, scripts), at
  the cost of one tick of latency. All ``MujocoController`` s must be
  ``thread_safe``.
- **Timestep.** ``timestep`` is 0.002 s by default; 0.004 s halves the cost and
  is fine for many robots with the default implicit integrator.
- **Simple collision geometry.** Robot variants with primitive collision shapes
  (capsules, boxes) are much cheaper than mesh collisions. Menagerie's ``mjx_*``
  variants are a good source.
- **Solver settings.** ``iterations``, ``tolerance``, ``cone`` and ``solver``
  are exposed on ``MujocoWorld``.
- **Pool sizes.** ``adoption_pool``, ``coupling_pool`` and ``mirror_pool``
  compile spare bodies into the world; each one costs a little every step.
  Size them for what the scene needs.
- **Large levels.** ``share_radius`` limits shared static geometry to what's
  near robots. A very detailed triangle mesh can become thousands of MuJoCo
  pieces (a warning says so); use a simpler collision mesh.

Recompiles (adding robots, moving shared static bodies, structural overrides)
run on a worker thread without a frame hitch, but they're meant for occasional
changes, not every frame. ``get_stats()["recompiles"]`` counts them, and the
log says why each one happened.
