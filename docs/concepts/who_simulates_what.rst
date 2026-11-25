Who simulates what
==================

Every body in a scene is simulated by exactly one engine. Where two bodies of
different engines meet, the extension gives each engine a stand-in for the
other's body.

.. list-table::
   :header-rows: 1
   :stub-columns: 1
   :widths: 20 20 20 20 20

   * -
     - MuJoCo body
     - Godot ``RigidBody3D``
     - Godot kinematic body
     - Godot ``StaticBody3D``
   * - **MuJoCo body**
     - MuJoCo contacts
     - near a robot: coupled or adopted (MuJoCo contacts); elsewhere: a mirror
     - a mirror (immovable)
     - shared static geoms
   * - **Godot body**
     - a proxy (immovable)
     - Godot physics
     - Godot physics
     - Godot physics

Kinematic bodies are ``AnimatableBody3D`` and ``CharacterBody3D``.

The stand-ins
-------------

**Proxies** (MuJoCo to Godot)
   A kinematic body in Godot's physics server for every MuJoCo body with
   collision geoms, moved every tick through the server. Godot bodies bounce off
   it, and physics queries return its ``MujocoBody`` handle as the collider.
   Toggle with ``MujocoWorld.proxies``.

**Shared static geometry** (Godot to MuJoCo)
   ``StaticBody3D`` collision shapes on ``share_layers`` become fixed MuJoCo
   geoms. Triangle meshes become convex prisms behind their faces. Changes to
   shared bodies recompile the world.

**Mirrors** (Godot to MuJoCo)
   A MuJoCo body that follows a moving Godot body (on ``mirror_layers``) and
   that MuJoCo can't push. Bodies spawned at runtime take pre-compiled spares
   from ``mirror_pool``.

**Coupling** (Godot rigid bodies near robots)
   A free MuJoCo body with the Godot body's mass and inertia, started from the
   Godot body's state every tick. MuJoCo resolves its contacts with robots using
   both masses, and its change of momentum is applied back to the Godot body as
   an impulse, so momentum is conserved across the engines. Spares come from
   ``coupling_pool``; with ``coupling = Kinematic``, coupled bodies are plain
   mirrors instead.

**Adoption** (Godot rigid bodies inside an interaction volume)
   The Godot body is frozen and MuJoCo simulates it entirely, with MuJoCo's
   contact model, until it leaves the volume and slows down; then it's handed
   back with its velocities. Mass, center of mass and full inertia come from
   Godot's physics state, so momentum carries over exactly. Spares come from
   ``adoption_pool``; ``"exact"`` bodies get a dedicated spare with their real
   shapes.

Consequences
------------

- Physically accurate robot-object interaction (grasping, pushing with
  friction) happens inside interaction volumes, where objects are adopted.
  Outside them, Godot rigid bodies are coupled: correct momentum, but each
  engine keeps resolving its own contacts.
- Contacts between two Godot bodies are always Godot's, even next to a robot.
  A box adopted by a gripper and a Godot box it touches are resolved by Godot.
- Godot sees MuJoCo bodies with the poses of the current tick; MuJoCo sees Godot
  bodies one tick late.
- Raycasts, shape queries and ``Area3D`` see robots through their proxies with
  no extra work.
