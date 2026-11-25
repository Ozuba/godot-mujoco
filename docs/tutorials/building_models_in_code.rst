Building models in code
=======================

``MujocoModel`` wraps a MuJoCo *spec*, the editable form of a model, so models
can be created and edited from GDScript at runtime or in the editor. Editing a
model recompiles its instances.

From MJCF text
--------------

.. code-block:: gdscript

   var m := MujocoModel.from_string("""
   <mujoco><worldbody>
     <body name="box" pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.1 0.1"/></body>
   </worldbody></mujoco>""")
   var inst := MujocoModel3D.new()
   inst.model = m
   add_child(inst)

``validate()`` returns ``""`` or MuJoCo's compile error; ``to_mjcf()`` and
``save_mjcf(path)`` serialize the model. ``save_mjcf`` is also how a URDF, or a
model built in code, becomes an editable MJCF file.

Element by element
------------------

``get_world_body()`` returns the root of the element tree. Elements expose every
field of MuJoCo's ``mjs*`` structs as properties with MuJoCo's field names,
in MuJoCo's coordinates (Z up, relative to the parent body):

.. code-block:: gdscript

   var m := MujocoModel.new()
   var pole := m.get_world_body().add_body("pole")
   pole.pos = Vector3(0, 0, 1)
   var hinge := pole.add_joint("hinge")
   hinge.type = 3                                        # mjJNT_HINGE
   hinge.axis = Vector3(0, 1, 0)
   var rod := pole.add_geom("rod")
   rod.type = 3                                          # mjGEOM_CAPSULE
   rod.fromto = PackedFloat64Array([0, 0, 0, 0, 0, -0.5])
   rod.size = PackedFloat64Array([0.02, 0, 0])           # packed arrays keep double precision

   var motor := m.add_actuator("motor")
   motor.set_to_motor()
   motor.set_field("target", "hinge")

- ``MujocoSpecBody``: ``add_body``, ``add_joint``, ``add_free_joint``,
  ``add_geom``, ``add_site``, ``add_camera``, ``add_light``, ``add_frame``, and
  ``get_bodies`` / ``get_geoms`` / ``get_joints`` / ``get_sites`` /
  ``get_parent``.
- ``MujocoModel``: ``add_actuator``, ``add_sensor``, ``add_tendon``,
  ``add_equality``, ``add_exclude``, ``add_keyframe``, ``add_material``,
  ``add_mesh(name, vertices, faces)``, and ``find_*`` for every element kind.
- ``MujocoSpecActuator``: ``set_to_motor``, ``set_to_position(kp, kv)``,
  ``set_to_velocity(kv)``, ``set_to_damper(kv)``, like MJCF's shortcut elements.
- Every element: ``get_field_names()``, ``get_field``, ``set_field``,
  ``remove()``, ``name``.

Enumerations (geom and joint types) are MuJoCo's numbers; see MuJoCo's
documentation for ``mjtGeom`` and ``mjtJoint``.

Composing in code
-----------------

``attach(child, at, prefix)`` copies another model's contents onto a body or
site of this one, prefixing every name, which is the code equivalent of nesting
instances under a ``MujocoAttachment3D``:

.. code-block:: gdscript

   var arm: MujocoModel = load("res://robots/panda_nohand.mjcf").duplicate()
   var hand: MujocoModel = load("res://robots/hand.mjcf")
   arm.attach(hand, arm.find_body("link7"), "hand/")

Per-instance changes
--------------------

To change a model for one instance only, don't edit the shared resource: use
overrides (``inst.set("joint/hinge/damping", 0.5)``), described in
:doc:`importing_models`.
