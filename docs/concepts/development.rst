Development
===========

Repository layout
-----------------

.. list-table::
   :widths: 30 70

   * - ``src/``
     - the GDExtension (C++17, godot-cpp)
   * - ``addons/godot_mujoco/``
     - the addon as users install it; the build writes the libraries here
   * - ``doc_classes/``
     - the class reference (Godot XML), compiled into the editor library and
       turned into the :doc:`../classes/index` pages
   * - ``demo/``
     - the showcase project
   * - ``tests/``
     - the test project and the test runner
   * - ``tools/``
     - build, CI and documentation scripts
   * - ``thirdparty/``
     - fetched dependencies (git-ignored), pinned by ``thirdparty/fetch.sh``
   * - ``docs/``
     - this documentation; ``docs/SPEC.md`` and ``docs/DECISIONS.md`` record the
       design and every decision taken while implementing it

Running the tests
-----------------

.. code-block:: bash

   python3 -m venv --system-site-packages .venv
   .venv/bin/python -m pip install mujoco-core==4.0.1   # reference runs against MuJoCo's own bindings
   GODOT=/path/to/Godot_v4.7.1-stable_linux.x86_64 tests/run_all.py

The runner imports both projects, runs every test and prints a table with the
measured values: trajectories against MuJoCo's own bindings, momentum
conservation through coupling and adoption, restitution, threading, editor
behaviour, the showcase and an exported build. It needs a display for the
rendering check; ``--skip-render`` skips it. ``tools/ci.sh`` does the whole
clean run (fetch, build, venv, tests), downloading the pinned Godot when
``GODOT`` isn't set.

A single test:

.. code-block:: bash

   cd tests/project
   $GODOT --headless --path . --import      # twice on a fresh checkout
   $GODOT --headless --path . --fixed-fps 60 res://main.tscn -- --test=pendulum

Class reference
---------------

The class reference is written once, in ``doc_classes/*.xml``, and used twice:
compiled into the editor library (the editor's built-in help), and converted to
these pages.

.. image:: ../img/editor_help.png
   :alt: The built-in help page of MujocoWeld3D in the Godot editor

After changing the API:

.. code-block:: bash

   cd docs
   make extract GODOT=/path/to/godot   # refresh the XML skeletons (existing text is kept)
   python3 ../tools/check_docs.py      # lists anything undocumented
   make rst                             # regenerate classes/ from the XML
   make html                            # build this site into _build/html

``tools/check_docs.py`` runs in CI and fails on undocumented members.

Building the documentation
--------------------------

.. code-block:: bash

   pip install -r docs/requirements.txt
   cd docs && make html

Screenshots come from the showcase (``--view``, ``--no-hud`` and ``--shot``,
see :doc:`../tutorials/showcase`).
