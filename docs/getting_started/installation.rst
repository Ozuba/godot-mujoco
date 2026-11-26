Installation
============

Requirements
------------

- **Godot 4.7** (tested with 4.7.1). Any 4.7.x editor or export template works.
- **Linux x86_64.** Other platforms aren't built yet (see :doc:`../concepts/limitations`).
- To build from source: CMake 3.17 or newer, a C++17 compiler, git and curl.

The addon ships MuJoCo itself (version 4.0.1, the official release build); you
don't need to install MuJoCo separately.

Installing the addon
--------------------

The addon is the ``addons/godot_mujoco/`` folder:

.. code-block:: text

   addons/godot_mujoco/
   ├── godot_mujoco.gdextension
   ├── icons/
   └── bin/
       ├── libgodot_mujoco.linux.template_debug.x86_64.so    # editor and debug exports
       ├── libgodot_mujoco.linux.template_release.x86_64.so  # release exports
       ├── libmujoco.so.4.0.1
       ├── LICENSE.mujoco
       └── NOTICE.mujoco

Copy it (or symlink it) into your project so that the path is
``res://addons/godot_mujoco/``, then open the project in the editor. It's a
GDExtension: there is no plugin to enable in Project Settings.

.. note::

   Godot discovers new extensions during a project's first filesystem scan, so
   model files (``.mjcf``, ``.urdf``) are imported from the **next** scan on.
   After installing, restart the editor once. In scripts and CI, run the import
   twice: ``godot --headless --path my_project --import``.

Building from source
--------------------

.. code-block:: bash

   git clone https://github.com/Ozuba/godot-mujoco
   cd godot-mujoco
   thirdparty/fetch.sh   # godot-cpp, MuJoCo and test models at pinned versions
   tools/build.sh        # both libraries into addons/godot_mujoco/bin/

``tools/build.sh debug`` or ``tools/build.sh release`` builds one of the two.
The debug library is what the editor loads; release exports need the release
library.

Pinned dependencies:

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Dependency
     - Version
     - Notes
   * - Godot
     - 4.7 (tested with 4.7.1)
     -
   * - godot-cpp
     - 10.0.0-stable
     - built with ``GODOTCPP_API_VERSION=4.7``
   * - MuJoCo
     - 4.0.1
     - official Linux x86_64 release, shipped in ``bin/``
   * - MuJoCo Menagerie
     - commit ``eea4c74``
     - test and demo models only (Franka Panda, Unitree Go2)

Getting robot models
--------------------

MuJoCo Menagerie is the best source of ready-to-use robots. Its entry files are
``.xml``; Godot only hands ``.xml`` files to the MuJoCo importer when the
Project Setting ``physics/mujoco/import_xml`` is on (it's off by default so
unrelated XML files aren't claimed). Either turn it on and restart the editor,
or rename the entry file to ``.mjcf`` (included files keep their names).

URDF files work too; ``package://`` paths resolve against the Project Setting
``physics/mujoco/package_roots``. See :doc:`../tutorials/importing_models`.

Running the demo
----------------

The repository's ``demo/`` folder is a Godot project showing every feature (see
:doc:`../tutorials/showcase`). After building:

.. code-block:: bash

   tests/setup_models.sh demo                       # link the Menagerie models into it
   godot --headless --path demo --import             # twice on a fresh checkout
   godot --headless --path demo --import
   godot --path demo                                 # run the showcase
