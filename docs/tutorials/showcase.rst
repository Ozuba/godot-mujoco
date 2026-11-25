The showcase demo
=================

The repository's ``demo/`` project opens on ``interaction.tscn``: six stations,
each demonstrating one part of the integration, in one scene. A guide line at the
bottom of the screen explains the station you're looking at, and hovering
anything shows what a Godot raycast reports there.

.. image:: ../img/showcase_hud.png
   :alt: The showcase with its overlays: statistics at the top, the guide line at the bottom

Controls
--------

.. list-table::
   :widths: 30 70

   * - **1-6**, **0**
     - visit a station, back to the overview
   * - Left click
     - throw a ball where you click
   * - Ctrl + left drag
     - grab any robot link, crate or ball (a ``MujocoPerturber`` node)
   * - Right drag, wheel
     - orbit, zoom
   * - **F1**
     - toggle debug draw
   * - **P**
     - pause MuJoCo

The stations are nodes in the scene: open it in the editor to see how each is
built. Stations 4-6 have their own scripts in ``demo/stations/``.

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

Command-line options
--------------------

``interaction.gd`` accepts a few options after ``--``:

- ``--view=<0-6>``: start at a station;
- ``--debug``: start with debug draw;
- ``--no-hud``: hide the overlays (for screenshots);
- ``--shot=<file.png>@<tick>[,...]``: save screenshots at given ticks;
- ``--smoke=<out.json>``: run headless for 40 seconds and check that every
  station did its job (used by the test suite).

``main.tscn`` is a smaller scene: the Panda waves, the Go2 stands, and a Collada
URDF arm swings.
