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

   Godot discovers new extensions during a project's first filesystem scan,
   before the addon's importers exist. In the editor that's handled for you:
   model files already in the project are imported as soon as the scan ends.
   In scripts and CI, run the import twice:
   ``godot --headless --path my_project --import``. On a brand-new project the
   first pass may end with a crash in Godot itself after its work is done
   (Godot 4.7.1); the second pass imports the models.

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

MuJoCo Menagerie is the best source of ready-to-use robots. Copy a robot's
folder into your project as downloaded: its ``.xml`` files are imported as
models, and XML files that aren't models are left alone.

URDF robot descriptions work too: copy the ROS package folder (with its
``package.xml`` and meshes), and ``package://`` paths are found in it. See
:doc:`../tutorials/importing_models`.

Running the demo
----------------

The repository's ``demo/`` folder is a Godot project showing every feature (see
:doc:`../tutorials/showcase`). After building:

.. code-block:: bash

   tests/setup_models.sh demo                       # link the Menagerie models into it
   godot --headless --path demo --import             # twice on a fresh checkout
   godot --headless --path demo --import
   godot --path demo                                 # run the showcase
