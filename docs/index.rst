:allow_comments: False

godot-mujoco Documentation
==========================

.. image:: img/showcase_overview.png
   :align: center
   :alt: The godot-mujoco showcase: eight stations with robots and Godot physics in one scene

**godot-mujoco** embeds the `MuJoCo <https://mujoco.org>`__ physics engine in
Godot 4 as a GDExtension. Robots and mechanisms are MuJoCo models, simulated by
MuJoCo with its accuracy, while the rest of the scene stays ordinary Godot
physics (Jolt). The two engines interact: Godot bodies collide with robots,
robots stand on Godot floors, and grippers pick up Godot objects.

- **Robots are nodes.** Import an MJCF or URDF file, drop a ``MujocoModel3D``
  into the scene, pose it in the inspector, animate it, script it.
- **MuJoCo where it matters.** Generalized coordinates, real actuators,
  elliptic friction cones, sensors, equality constraints and a fixed 2 ms
  timestep independent of the frame rate.
- **Two engines, one scene.** Raycasts and ``Area3D`` see robots, Godot bodies
  push and get pushed with their real masses, and objects near a gripper are
  simulated by MuJoCo for exact grasping.
- **Control at any rate.** Set actuator targets from ``_physics_process``, or
  run a ``MujocoController`` between MuJoCo substeps at 500 Hz, with Jacobians,
  mass matrix and inverse dynamics available from GDScript.

.. toctree::
   :hidden:
   :maxdepth: 2
   :caption: Getting Started
   :name: sec-get-started

   getting_started/introduction
   getting_started/installation
   getting_started/first_robot

.. toctree::
   :hidden:
   :maxdepth: 2
   :caption: Tutorials
   :name: sec-tutorials

   tutorials/importing_models
   tutorials/controlling_robots
   tutorials/godot_interaction
   tutorials/attachments_welds_contacts
   tutorials/building_models_in_code
   tutorials/debugging_performance
   tutorials/showcase

.. toctree::
   :hidden:
   :maxdepth: 2
   :caption: Core Concepts
   :name: sec-concepts

   concepts/architecture
   concepts/who_simulates_what
   concepts/limitations
   concepts/development

.. toctree::
   :hidden:
   :maxdepth: 1
   :caption: Class reference
   :name: sec-class-ref

   classes/index
