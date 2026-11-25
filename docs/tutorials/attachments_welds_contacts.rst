Attachments, welds and contacts
===============================

Attaching nodes to robot links
------------------------------

``MujocoAttachment3D`` follows a body or a site of its nearest ``MujocoModel3D``
ancestor, like ``BoneAttachment3D`` follows a bone. Its children follow along:
meshes, cameras, lights, ``Area3D`` s, particles, gameplay nodes.

.. image:: ../img/editor_inspector_attachment.png
   :alt: The inspector of a MujocoAttachment3D with body and site dropdowns
   :width: 380

- **Body** / **Site**: the name to follow. Both are dropdowns listing the
  model's bodies and sites; set exactly one.
- **Offset**: apply ``offset_transform``, the attachment's pose relative to the
  body or site. Move the attachment in the editor to change it: in the editor,
  attachments snap to the model's initial pose so scenes can be laid out without
  running.

A camera on a robot's wrist:

.. code-block:: text

   Panda (MujocoModel3D)
   └── Wrist (MujocoAttachment3D, body = "hand")
       └── Camera3D

The node's global transform is set every tick, with physics interpolation for
smooth rendering. Its own ``transform`` is driven; don't animate it.

Mounting one robot on another
-----------------------------

A ``MujocoModel3D`` under an attachment is attached to that body in MuJoCo:
MuJoCo simulates arm and gripper as one mechanism. The attachment frame is the
attachment's offset times the child's transform relative to it.

.. code-block:: text

   Arm (MujocoModel3D: panda_nohand.mjcf)
   └── Flange (MujocoAttachment3D, body = "link7")
       └── Gripper (MujocoModel3D: hand.mjcf)

The child's root body must not have a free joint (it would be a separate body),
and each instance keeps its own keyframe and overrides.

Contact signals in the Node dock
--------------------------------

Turn on **Contact Monitor** on an attachment that follows a body, and it emits:

- ``contact_started(other)`` when the body starts touching something;
- ``contact_ended(other)`` when it stops.

``other`` is a ``MujocoBody`` handle for MuJoCo bodies, or the Godot node for
static, mirrored, coupled or adopted Godot bodies. Connect them in the Node dock
like ``RigidBody3D.body_entered``, no code needed to wire them. Contact
monitoring costs a little time, so it's off by default.

From code, the same signals exist on the ``MujocoBody`` handle:

.. code-block:: gdscript

   var hand := arm.body("hand")
   hand.contact_monitor = true
   hand.contact_started.connect(func(other): print("touched ", other))

``body.get_contacts()`` returns the current contacts with position, normal,
force, depth and the other body.

Welding bodies together: MujocoWeld3D
-------------------------------------

``MujocoWeld3D`` holds two MuJoCo bodies together, like a ``Joint3D`` for MuJoCo:
rigidly (``TYPE_WELD``) or at a point, free to rotate (``TYPE_CONNECT``).

- **Node A** / **Node B**: a ``MujocoAttachment3D`` following a body, or a
  ``MujocoModel3D`` (its root body, or the one named in **Body A** /
  **Body B**). An empty path is the world, so one node pins a body in space.
- **Active**: toggle it at runtime. The bodies are held at the relative pose
  they have at the moment it activates, so nothing jumps.

.. figure:: ../img/station_weld.png
   :alt: A Panda carrying a crate held by a MujocoWeld3D

   Station 5: the fingertip attachment's ``contact_started`` signal switches on
   a ``MujocoWeld3D``, and the Panda carries the crate to the tray.

The showcase's weld station is a scene plus a few lines of script:

.. code-block:: text

   WeldStation (Node3D, weld_station.gd)
   ├── Panda (MujocoModel3D)
   │   ├── Hand (MujocoAttachment3D, body = "hand")
   │   └── Fingertip (MujocoAttachment3D, body = "left_finger", contact_monitor = on)
   ├── Crate (MujocoModel3D)
   └── Weld (MujocoWeld3D, node_a = ../Panda/Hand, node_b = ../Crate, active = off)

.. code-block:: gdscript

   # Connected to Fingertip.contact_started in the scene.
   func _on_fingertip_contact(other: Object) -> void:
       if other is MujocoBody and other.instance == crate:
           $Weld.active = true      # held at its current pose relative to the hand

   func _release() -> void:
       $Weld.active = false         # the crate falls

The constraint is compiled into the MuJoCo world: a weld present at startup is
part of the first compile; adding one later, or changing its nodes, recompiles
once in the background. It keeps its state across later recompiles.

.. note::

   Godot bodies can't be welded. To grasp a Godot ``RigidBody3D``, let the robot
   adopt it (``interaction_radius``, see :doc:`godot_interaction`).

Constraints from the model and from code
----------------------------------------

Equality constraints defined in the MJCF (``<equality><weld .../>``) are
available as handles:

.. code-block:: gdscript

   var hold := crate_model.equality("hold")
   hold.activate()        # hold the bodies where they are now
   hold.active = false    # let go

Between bodies of different instances, without a node:

.. code-block:: gdscript

   var weld := world.add_weld(arm.body("hand"), box.body("box"))
   # once weld.is_valid() (after the background recompile):
   weld.activate()
