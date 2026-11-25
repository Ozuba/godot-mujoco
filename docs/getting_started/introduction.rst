Introduction
============

What it is
----------

godot_mujoco is a Godot 4 extension that runs MuJoCo next to Godot's own physics
engine. It is a *co-solver*, not a replacement: MuJoCo simulates the robots and
mechanisms you place as ``MujocoModel3D`` nodes, and Godot's physics engine
(Jolt by default) keeps simulating everything else. The extension keeps the two
in step every physics tick and lets them touch each other.

.. image:: ../img/station_pick_place.png
   :alt: A Franka Panda picking Godot boxes off a pedestal and dropping them in a Godot bin

Why MuJoCo for robots
---------------------

Game physics engines, Jolt included, simulate each link of a robot as a free
body held together by joint constraints. That works for ragdolls, but long
chains with very different masses (a heavy base, light fingers) tend to stretch
or jitter, and the joints have only simple motors.

MuJoCo simulates a robot in its joint coordinates, so a 7-joint arm stays a
7-joint arm. It brings the features robot models are written for: position and
velocity servos, motors with gear ratios, joint damping, armature and friction
loss, elliptic and torsional friction for grasping, sensors, tendons and
equality constraints. It reads the standard robot formats (MJCF, URDF), so the
models in `MuJoCo Menagerie <https://github.com/google-deepmind/mujoco_menagerie>`__
and manufacturers' URDFs load as they are.

Godot brings the rest: the editor, scenes, rendering, scripting, animation,
input, audio and exports for every platform Godot supports.

How the two engines meet
------------------------

Each ``World3D`` with at least one ``MujocoModel3D`` gets one MuJoCo world.
Around it, the extension builds stand-ins so each engine sees the other's
bodies:

- **Proxies:** every MuJoCo body gets a kinematic body in Godot's physics.
  Godot bodies bounce off robots, and raycasts, shape queries and ``Area3D``
  report them (the collider is a ``MujocoBody`` handle).
- **Static geometry:** ``StaticBody3D`` collision shapes become MuJoCo geoms,
  so robots stand on Godot floors and walk up Godot stairs, triangle meshes
  included.
- **Mirrors and coupling:** moving Godot bodies appear in MuJoCo. Kinematic
  ones push robots like immovable objects; ``RigidBody3D`` s near a robot are
  coupled, so both bodies react with their real masses and momentum is
  conserved across the engines.
- **Adoption:** a ``RigidBody3D`` inside a robot's interaction radius is handed
  over to MuJoCo entirely, so a gripper holds it with MuJoCo's friction model.
  It's handed back when it leaves.

:doc:`../concepts/who_simulates_what` explains each of these in detail.

When to use it
--------------

Good fits:

- robot visualization and digital twins in rich, interactive environments;
- human-robot interaction, teleoperation interfaces, operator training;
- games and simulations where robots must behave like real ones;
- prototyping controllers (IK, computed torque, LQR) and teaching.

Not (yet) a good fit:

- large-scale reinforcement learning: there is one world per process and no
  batched or GPU stepping; use MuJoCo, MJX or Isaac Lab directly;
- perception pipelines that need realistic sensor noise models;
- scenes where precise contact between *Godot* objects matters: only bodies
  near robots get MuJoCo's contact model.

See :doc:`../concepts/limitations` for the full list.
