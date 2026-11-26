The showcase demo
=================

The repository's ``demo/`` project opens on ``interaction.tscn``: eight stations,
each demonstrating one part of the integration, in one scene. A guide line at the
bottom of the screen explains the station you're looking at, and hovering
anything shows what a Godot raycast reports there, and what MuJoCo's exact ray
(``MujocoWorld.cast_ray``) hits.

.. image:: ../img/showcase_hud.png
   :alt: The showcase with its overlays: statistics at the top, the guide line at the bottom

Controls
--------

.. list-table::
   :widths: 30 70

   * - **1-8**, **0**
     - visit a station, back to the overview
   * - Left click
     - throw a ball where you click
   * - Ctrl + left drag
     - grab any robot link, crate or ball (a ``MujocoPerturber`` node)
   * - Right drag, wheel
     - orbit, zoom
   * - **F1**
     - toggle debug draw (collision geoms, contacts and forces, joint axes and
       limits, adopted bodies)
   * - **P**
     - pause MuJoCo

The stations are nodes in the scene: open it in the editor to see how each is
built. Stations 4-8 have their own scripts in ``demo/stations/``.

1. Turnstile: mirrors
---------------------

.. image:: ../img/station_turnstile.png
   :alt: Station 1

A Godot ``AnimatableBody3D`` sweeps 15 MuJoCo crates around a Godot pen. MuJoCo
sees the turnstile as a mirror, a body it can't push back, and the pen walls as
shared static geometry. See :doc:`godot_interaction`.

2. Pick and place: adoption
---------------------------

.. image:: ../img/station_pick_place.png
   :alt: Station 2

The Panda grasps Godot ``RigidBody3D`` boxes off a pedestal. Inside its
``interaction_radius`` MuJoCo simulates each box, so the gripper holds it with
MuJoCo's friction; dropped in the Godot bin, Godot takes it back. The arm is
driven by setting its position servos' targets from ``interaction.gd``.

3. Ball rain: reaction coupling
-------------------------------

.. image:: ../img/station_ball_rain.png
   :alt: Station 3

Godot balls hit a Go2 holding its stance under a 12-joint PD controller in
``_physics_process``. Each contact is resolved with both masses: the dog feels
the hits and recovers.

4. Trimesh terrain
------------------

.. image:: ../img/station_terrain.png
   :alt: Station 4

A staircase and a bumpy valley built as one Godot triangle mesh
(``ConcavePolygonShape3D``), represented exactly in MuJoCo. The MuJoCo humanoid
ragdolls down it and is put back every 7 seconds.

5. Weld & IK
------------

.. image:: ../img/station_weld.png
   :alt: Station 5

A Panda reaches a crate with damped least-squares IK on its Jacobian. When its
fingertip touches the crate, the fingertip attachment's ``contact_started``
signal, connected in the scene, switches on a ``MujocoWeld3D``; the arm carries
the crate to the tray and lets go. See :doc:`attachments_welds_contacts`.

6. Controller
-------------

.. image:: ../img/station_controller.png
   :alt: Station 6

A ``MujocoController`` runs LQR between MuJoCo substeps, 500 times a second, and
keeps a cart-pole upright through a shove every 4 seconds. Ctrl + drag the pole
to try it yourself. See :doc:`controlling_robots`.

7. Deformables
--------------

.. image:: ../img/station_deformables.png
   :alt: Station 7

A cloth hammock (a 2D flex pinned to four posts) catches MuJoCo balls, and a
soft cube (a 3D flex) drops onto a height-field mound and wobbles. Both are
drawn every tick from MuJoCo's vertex positions. Godot sees them too: thrown
balls bounce off the cloth (its flex proxy, a moving triangle mesh) and roll
over the mound (a static triangle mesh). The flexes hold together with soft edge
constraints rather than ``<elasticity>``, which in MuJoCo 4 needs the Euler or
discrete integrator for the whole world. Models: ``demo/models/showcase/hammock.mjcf``
and ``jelly.mjcf``.

8. Tendons & mocap
------------------

.. image:: ../img/station_tendons.png
   :alt: Station 8

The crane's hook is a mocap body that the station script moves in a circle
through ``MujocoBody.global_transform``. It carries a load on a rope (a spatial
tendon whose length limit makes it slack when shorter) and a cable (a 1D flex
pinned to the hook). Beside it, an Atwood machine hangs two weights on one tendon
wrapped over a wheel; ``MujocoTendon`` reports its length and the force in the
HUD. Models: ``crane.mjcf`` and ``pulley.mjcf``.

Command-line options
--------------------

``interaction.gd`` accepts a few options after ``--``:

- ``--view=<0-8>``: start at a station;
- ``--debug``: start with debug draw;
- ``--no-hud``: hide the overlays (for screenshots);
- ``--shot=<file.png>@<tick>[,...]``: save screenshots at given ticks;
- ``--smoke=<out.json>``: run headless for 40 seconds and check that every
  station did its job (used by the test suite).

``main.tscn`` is a smaller scene: the Panda waves, the Go2 stands, and a Collada
URDF arm swings.
