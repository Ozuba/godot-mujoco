Your first robot
================

This page takes a Franka Panda from a model file to a moving robot in about ten
minutes. It assumes the addon is installed (:doc:`installation`).

1. Import the model
-------------------

Copy the Panda from MuJoCo Menagerie (``franka_emika_panda/``, with its
``assets/`` folder) into your project, for example under ``res://robots/panda/``.
Rename ``scene.xml`` to ``scene.mjcf``, or turn on
``physics/mujoco/import_xml`` and restart the editor.

Select the file in the FileSystem dock. The Import dock shows it as a
**MuJoCo Model (MJCF)**:

.. image:: ../img/editor_import_dock.png
   :alt: The Import dock showing a MuJoCo model's import options
   :width: 300

The import produces a ``MujocoModel`` resource that contains the model and every
mesh and texture it needs, so exported games don't need the source files. The
options are explained in :doc:`../tutorials/importing_models`.

2. Place it in a scene
----------------------

Create a 3D scene, add a **MujocoModel3D** node and drag ``scene.mjcf`` onto its
**Model** property (or create it from code, below). The robot appears in the
viewport in its initial pose. Set **Keyframe** to ``home``: the dropdown lists
the model's keyframes.

.. image:: ../img/editor_inspector_model3d.png
   :alt: The inspector of a MujocoModel3D: model summary, body tree, keyframe, pose sliders
   :width: 420

The inspector shows a summary of the model and its body tree, and the
**Pose** and **Control** sections have a slider per joint and actuator: drag
them to pose the robot without running anything.

.. image:: ../img/editor_scene_tree.png
   :alt: A scene with a MujocoWorld, robots, an attachment and a MujocoPerturber
   :align: right
   :width: 260

Add a floor: a ``StaticBody3D`` with a ``CollisionShape3D`` (a
``WorldBoundaryShape3D`` or a big box). Godot's static geometry is shared into
MuJoCo automatically. Add a camera and a light, and press **Play**: the Panda
holds its home pose under its own position servos.

.. tip::

   Menagerie's ``scene.xml`` files contain their own floor. That's fine for a
   first test; for your own scenes, load the robot file itself (``panda.xml``)
   and use Godot floors, so robots and Godot bodies share the same ground.

3. Make it move
---------------

Attach a script to the scene root:

.. code-block:: gdscript

   extends Node3D

   @onready var arm: MujocoModel3D = $Panda
   var home: PackedFloat64Array

   func _ready() -> void:
       home = arm.get_ctrl()          # the actuators' targets in the home keyframe

   func _physics_process(_delta: float) -> void:
       var t := Time.get_ticks_msec() / 1000.0
       var u := home.duplicate()
       u[0] += 0.6 * sin(t)            # swing the first joint's position servo
       u[7] = 127.5 + 127.5 * sin(2.0 * t)   # open and close the gripper (0-255)
       arm.set_ctrl(u)

``set_ctrl`` sets every actuator at once. One actuator at a time works too, by
name, through a *handle*:

.. code-block:: gdscript

   arm.actuator("actuator1").control = 0.5
   print(arm.joint("joint1").position)               # radians
   print(arm.body("hand").global_transform.origin)   # Godot world coordinates

The same in code
----------------

.. code-block:: gdscript

   var arm := MujocoModel3D.new()
   arm.model = load("res://robots/panda/scene.mjcf")
   arm.keyframe = "home"
   add_child(arm)

Throw something at it
---------------------

Add a ``RigidBody3D`` ball and give it a ``linear_velocity`` toward the arm: it
bounces off, and the arm feels the hit, because the extension couples Godot
bodies to the robots they touch. Add a ``MujocoPerturber`` node anywhere in the
scene to grab and drag any link with **Ctrl + left mouse** while the game runs.

Next steps
----------

- :doc:`../tutorials/controlling_robots`: actuators, scripts and 500 Hz
  controllers.
- :doc:`../tutorials/godot_interaction`: how robots and Godot bodies interact.
- :doc:`../tutorials/showcase`: the demo project, with one station per feature.
