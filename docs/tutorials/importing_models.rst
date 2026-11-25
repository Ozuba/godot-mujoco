Importing models
================

Model files are *imported*, the way Godot imports glTF: the source file stays
the source of truth, and the import produces a self-contained ``MujocoModel``
resource. ``load("res://robots/panda.mjcf")`` returns that resource, in the
editor and in exported games.

Supported formats
-----------------

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Extension
     - Notes
   * - ``.mjcf``
     - MuJoCo's native format. Includes, meshes and textures resolve relative
       to the file, as in MuJoCo.
   * - ``.xml``
     - Imported only when the Project Setting ``physics/mujoco/import_xml`` is
       on, and only files whose root element is ``<mujoco>``. Changing the
       setting needs an editor restart.
   * - ``.urdf``
     - Read with MuJoCo's URDF reader. ``package://`` paths resolve against the
       ``package_roots`` import option. xacro must be expanded beforehand.

MuJoCo reads STL, OBJ and MSH meshes. Meshes in other formats (Collada
``.dae``, glTF), which many URDFs use, are converted with Godot's own importers
at import time, so they must be inside the project.

What the resource contains
--------------------------

The pre-processed MJCF text, plus every file it needs (meshes, textures, height
fields) in memory. MuJoCo reads them through its virtual file system, so at
runtime nothing is read from disk: models work from a ``.pck``. The **import
log**, shown in the inspector, lists every conversion and every file the model
depends on.

Import options
--------------

.. image:: ../img/editor_import_dock.png
   :alt: Import options of a MuJoCo model
   :align: right
   :width: 260

``package_roots``
   Folders that ``package://`` URIs resolve against (URDF). Defaults to the
   Project Setting ``physics/mujoco/package_roots``.

``concave_collision``
   What a concave collision mesh becomes. ``Hull`` (default): one convex hull,
   which is how MuJoCo treats every mesh, so the model behaves as it does in
   MuJoCo's own viewer. ``Decompose``: split into convex pieces with Godot's
   V-HACD, one geom each.

``default_up_axis``
   The ``up_axis`` new instances start with. MuJoCo and ROS use Z up; Godot
   uses Y up. ``Z`` rotates the model so its +Z is Godot's +Y and its +X points
   along Godot's -Z (forward).

``visual_meshes``
   Import the model's visual meshes as Godot visuals. Turn off for models you
   only simulate.

``fuse_static`` (URDF only)
   MuJoCo's URDF reader can fuse links joined by fixed joints into their
   parents. Off by default, so every link name (``tool0``, ``camera_link``)
   stays usable for handles and attachments.

Reimporting
-----------

Editing the main source file reimports it, and live instances recompile.
Changes to *included* files and meshes don't trigger a reimport (Godot tracks
one source file per import): use **Reimport** in the Import dock, or the
**Reimport model** button in a ``MujocoModel3D``'s inspector.

Editable visuals
----------------

To edit a robot's look (materials, extra meshes, LODs), choose **Import As:
MuJoCo Model as Scene** in the Import dock. The import becomes a scene: a
``MujocoModel3D`` root with ``visuals = NONE`` and one ``MujocoAttachment3D``
per body holding real ``MeshInstance3D`` nodes. Instance it and edit it like an
inherited glTF scene.

Placing models
--------------

A ``MujocoModel3D`` places its model at its global transform.

- **Fixed-base robots** (no free joint on the root body) are welded to the
  node: moving the node moves the robot, without recompiling. This is a
  teleport, so contacts don't see a base velocity; a robot on a moving
  platform should have the platform in MuJoCo.
- **Free-floating robots** (a free joint, like the Go2 or a humanoid) start at
  the node's transform. Later, move them with ``teleport(transform)``.

Per-instance changes: overrides
-------------------------------

Every MJCF attribute of every element can be changed per instance, without
touching the model file. In the inspector they appear as properties grouped by
element; in code they're properties named ``"<kind>/<name>/<attribute>"``:

.. code-block:: gdscript

   arm.set("joint/joint1/damping", 2.0)
   arm.set("geom/pad/friction", Vector3(1.2, 0.005, 0.0001))   # a geom named "pad"
   arm.set("body/link3/mass", 1.2)
   arm.set("actuator/actuator1/kp", 300.0)

Numeric attributes (masses, friction, damping, gains, ranges...) apply at
runtime immediately, without a recompile. Structural ones (geom types, adding
or removing elements) recompile the world in the background. All overrides are
stored in the ``overrides`` dictionary, and can be animated with an
``AnimationPlayer``.

Composing models
----------------

Put a ``MujocoAttachment3D`` under one ``MujocoModel3D`` and another
``MujocoModel3D`` under the attachment: the child model is attached to that
body, the way a gripper is mounted on an arm.

.. code-block:: text

   Arm (MujocoModel3D: panda_nohand.mjcf)
   └── Flange (MujocoAttachment3D, body = "link7")
       └── Gripper (MujocoModel3D: hand.mjcf)

Each instance keeps its own keyframe and overrides. See
:doc:`attachments_welds_contacts`.

Concave meshes in Godot scenes
------------------------------

This is about Godot's own collision shapes, not MuJoCo models: a
``ConcavePolygonShape3D`` (a triangle mesh) on a static body is represented
exactly in MuJoCo (:doc:`godot_interaction`). For dynamic bodies, which Godot
doesn't allow to use triangle meshes, split them into convex pieces with
**Project > Tools > MuJoCo: Decompose Concave Collision Shapes** (undoable), the
scene importer's advanced option ``mujoco/decompose_concave_collision``, or
``MujocoConvexDecomposition`` from code.
