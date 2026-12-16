Known limitations
=================

Platforms
---------

- Linux x86_64 and arm64, Windows x86_64 and macOS (universal) are built. The
  full test suite (reference comparisons, rendering, editor, exports) runs on
  Linux x86_64 only; the other platforms run a smoke subset.
- Windows builds use clang-cl: with MSVC, godot-cpp's engine classes miss their
  instance bindings (see ``DECISIONS.md`` D79).

Simulation
----------

- MuJoCo contacts can't bounce harder than a restitution of about 0.68; a Godot
  ``bounce`` above that is capped, with a warning. Less damped MuJoCo contacts
  become unstable.
- While a body is adopted, its ``linear_damp`` / ``angular_damp`` and ``Area3D``
  gravity overrides aren't applied, and changes to its mass, material or shapes
  aren't picked up until it's adopted again.
- Contacts between a Godot body and an adopted body are resolved by Godot only.
- Godot integrates rotation without gyroscopic terms, so a tumbling asymmetric
  Godot body doesn't conserve angular momentum even alone; coupled bodies
  inherit that.
- MuJoCo to Godot handovers are exact to about 1e-8, limited by Godot's
  single-precision body velocities.
- Godot bodies can't be welded with ``MujocoWeld3D``; use adoption.
- Spare bodies compiled for exact shapes (``"exact"`` adoption, exact coupling)
  aren't removed when no longer needed.

Rendering
---------

- ``visuals = SERVER`` isn't implemented yet and falls back to ``NODES``.
- Flex bodies, tendons and height fields aren't drawn as visuals.
- Joint limit arcs aren't drawn; the ``debug_draw`` flags stand in for gizmos.

API
---

- Mesh vertex and face data of a spec element can be set but not read back.
- Enumerations in the code-building API (geom and joint types) are MuJoCo's raw
  numbers, and spec elements use MuJoCo's coordinates (Z up).

Use cases
---------

- No batched or GPU stepping, and no Python interface: for large-scale
  reinforcement learning, use MuJoCo, MJX or Isaac Lab directly.
- No sensor noise models for cameras, depth or lidar.
