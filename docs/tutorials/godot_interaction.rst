Robots and Godot physics
========================

MuJoCo simulates the robots; Godot's physics engine simulates everything else.
This page shows what each kind of Godot body does when it meets a robot, and
how to tune it. :doc:`../concepts/who_simulates_what` has the full picture.

Floors, walls and terrain
-------------------------

Collision shapes on ``StaticBody3D`` nodes become static MuJoCo geoms, so robots
stand on Godot floors with no extra work. Boxes, spheres, capsules, cylinders,
convex meshes, height maps and world boundaries map exactly.

**Triangle meshes** (``ConcavePolygonShape3D``, what imported level geometry
usually is) are represented exactly too: MuJoCo collides any mesh as its convex
hull, so the extension turns a triangle mesh into convex prisms behind its
faces, merging flat neighbours. A floor of 1800 triangles becomes 7 pieces.

.. figure:: ../img/station_terrain.png
   :alt: The MuJoCo humanoid lying on a staircase built as one Godot triangle mesh

   Showcase station 4: the MuJoCo humanoid ragdolls down a staircase and a bumpy
   valley built as one Godot ``ConcavePolygonShape3D``.

Settings on ``MujocoWorld`` (or ``physics/mujoco/`` in Project Settings):

- ``share_static_geometry``: on by default.
- ``share_layers``: which collision layers are shared (layer 1 by default).
- ``share_radius``: if above zero, only shapes within this distance of a robot
  are shared, for large levels.

Moving a shared static body, or adding or removing one, recompiles the world in
the background (a few ticks late, no frame hitch).

Raycasts and areas see robots
-----------------------------

Every MuJoCo body has a **proxy**: a kinematic body in Godot's physics server,
moved every tick. Godot bodies bounce off robots, and physics queries return a
``MujocoBody`` handle as the collider:

.. code-block:: gdscript

   var hit := get_world_3d().direct_space_state.intersect_ray(query)
   if hit.collider is MujocoBody:
       var body: MujocoBody = hit.collider
       print("hit ", body.name, " of ", body.instance.name)

The showcase prints what's under the mouse this way.

Kinematic bodies push robots
----------------------------

``AnimatableBody3D`` and ``CharacterBody3D`` nodes get a **mirror** in MuJoCo: a
body that follows them and can't be pushed back, the same way they behave in
Godot. A door, a conveyor or a player character pushes robots and MuJoCo
objects.

.. figure:: ../img/station_turnstile.png
   :alt: A Godot turnstile sweeping MuJoCo crates

   Station 1: a Godot ``AnimatableBody3D`` turnstile sweeps 15 MuJoCo crates.

``mirror_layers`` chooses which layers are mirrored. Bodies spawned at runtime
take spare bodies from ``mirror_pool`` without recompiling; a shape the pool
can only approximate (a convex mesh) gets its exact shape after one background
recompile.

Rigid bodies: reaction coupling
-------------------------------

A Godot ``RigidBody3D`` that comes near a robot is **coupled**: MuJoCo resolves
its contacts with the robot using both bodies' real masses and inertias, and the
body's change of momentum goes back to Godot as an impulse. Momentum is
conserved across the two engines, so a light ball bounces off a heavy robot and
a heavy crate shoves a light one.

.. figure:: ../img/station_ball_rain.png
   :alt: Godot balls hitting a Unitree Go2

   Station 3: Godot balls rain on a Go2, which feels each hit and recovers.

``MujocoWorld.coupling`` switches between ``Reaction`` (default) and
``Kinematic``, where each engine treats the other's bodies as infinitely heavy.
``coupling_pool`` sets how many bodies can be coupled at once per shape type.

Rigid bodies: adoption, for grasping
------------------------------------

Inside a robot's **interaction radius**, a ``RigidBody3D`` is **adopted**:
MuJoCo simulates it entirely, with its friction model, until it leaves. That's
what makes grasping work: the Godot body is frozen and driven by MuJoCo while
the gripper holds it, then handed back with its momentum.

.. figure:: ../img/station_pick_place.png
   :alt: The Panda grasping a Godot box

   Station 2: the Panda picks up Godot boxes (adopted while held) and drops them
   in a Godot bin, where Godot takes them back.

Turn it on per robot with ``MujocoModel3D.interaction_radius`` (a few
centimetres is usually enough). World settings:

- ``adoptable_layers``: which layers can be adopted.
- ``adoption_pool``: spare bodies per shape type, the maximum adopted at once.
- ``release_speed`` / ``release_ticks``: how slow, and for how long, a body
  must be outside every volume before it's released.
- ``world.adopt(body)`` / ``world.release(body)`` force a handover.

What carries over to MuJoCo
~~~~~~~~~~~~~~~~~~~~~~~~~~~

You configure an adopted body the usual Godot way; its properties are copied at
adoption:

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Godot
     - MuJoCo
   * - ``mass``, center of mass, ``inertia``
     - the same mass, center of mass and full inertia, read from Godot's physics
       state, so momentum carries over exactly
   * - ``CollisionShape3D`` children
     - one fitted box, sphere, capsule or cylinder (see policies below)
   * - ``physics_material_override.friction`` / ``bounce``
     - contact friction and restitution
   * - ``mujoco_*`` metadata
     - torsional and rolling friction and other MuJoCo contact parameters
       (see `Contact parameters`_ below)
   * - ``gravity_scale``
     - how much gravity it feels
   * - ``collision_layer`` / ``collision_mask``
     - which MuJoCo bodies it collides with
   * - position, rotation, velocities
     - its starting state, handed back the same way

The metadata key ``mujoco_adoption`` sets a policy per body:

.. code-block:: gdscript

   box.set_meta("mujoco_adoption", "approximate")  # default: one fitted primitive
   box.set_meta("mujoco_adoption", "exact")        # its real convex shapes (one recompile the first time)
   box.set_meta("mujoco_adoption", "never")        # never adopted

Use ``"exact"`` for tools and odd shapes where a bounding primitive would grip
wrongly.

.. note::

   Properties are read once, at adoption. ``linear_damp`` / ``angular_damp`` and
   ``Area3D`` gravity overrides aren't applied while a body is adopted.

Contact parameters
------------------

Wherever a Godot body meets MuJoCo bodies (shared static geometry, mirrors,
coupled and adopted bodies), its contacts use its ``physics_material_override``:
``friction`` is MuJoCo's sliding friction, and ``bounce`` becomes the contact's
damping. Godot has no torsional or rolling friction, so by default those are
off (``condim`` 3).

Metadata on the body sets MuJoCo's other contact parameters. Set it before the
body enters MuJoCo; shared and mirrored bodies pick up changes at the next
recompile, adopted and coupled bodies at their next handover.

.. code-block:: gdscript

   # A floor that slows rolling balls: condim 6 adds torsional and rolling friction.
   floor.set_meta("mujoco_condim", 6)
   floor.set_meta("mujoco_friction", Vector3(1.0, 0.005, 0.02))  # sliding, torsional, rolling

   # A crate that resists twisting in a gripper: condim 4 adds torsional friction.
   crate.set_meta("mujoco_condim", 4)
   crate.set_meta("mujoco_friction", Vector3(0.8, 0.02, 0.0))

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Key
     - Type
     - Meaning
   * - ``mujoco_friction``
     - float or ``Vector3``
     - sliding friction, or (sliding, torsional, rolling); replaces the
       material's ``friction``
   * - ``mujoco_condim``
     - int
     - 1 (frictionless), 3 (sliding), 4 (+ torsional), 6 (+ rolling)
   * - ``mujoco_priority``
     - int
     - contact priority: the higher geom's parameters win outright
   * - ``mujoco_solref``
     - ``Vector2``
     - (time constant, damping ratio); replaces the ``bounce`` mapping
   * - ``mujoco_solimp``
     - ``Vector3`` or 5 numbers
     - (dmin, dmax, width[, midpoint, power])
   * - ``mujoco_margin`` / ``mujoco_gap``
     - float
     - contact detection margin, and the part of it where contacts don't push
       yet (meters)

When a Godot body touches a MuJoCo geom of the same priority, MuJoCo uses the
larger ``condim`` and the larger value of each friction component. Torsional or
rolling friction set on either side therefore applies to their contacts, and you
can configure it on the robot's geoms instead (``condim`` and ``friction`` in the
MJCF, or the instance's overrides). A body with ``bounce`` above 0 gets priority
1, so its own parameters, metadata included, win for its contacts.

Metadata with a wrong type or value is ignored, with a warning naming the body
and key.

Collision layers
----------------

Godot's ``collision_layer`` / ``collision_mask`` and MuJoCo's ``contype`` /
``conaffinity`` are the same thing and map one to one. Model geoms keep their
MJCF bits (MuJoCo's default 1/1 is Godot's layer 1); shared, mirrored and
adopted bodies keep their Godot layers; proxies use their geoms' bits.
