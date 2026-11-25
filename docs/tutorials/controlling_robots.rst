Controlling robots
==================

There are three places to put control code. Pick by how fast the loop has to
run; most robots use all three.

.. list-table::
   :header-rows: 1
   :widths: 25 20 55

   * - Where
     - Rate
     - Use it for
   * - MuJoCo actuators
     - every substep
     - holding joints with the robot's own servos; GDScript only sets targets
   * - ``_physics_process``
     - every physics tick (60 Hz)
     - high-level logic, state machines, IK, slow PD loops
   * - ``MujocoController``
     - every substep (500 Hz)
     - balance, torque control, computed torque, anything that needs a fast loop

MuJoCo steps on a fixed timestep (0.002 s by default) independent of Godot's
tick rate: at 60 Hz a tick runs 8 or 9 substeps (8.33 on average).

Reading and writing state
-------------------------

A ``MujocoModel3D`` gives access to its model in two ways.

**Handles** are small objects for one element, looked up by the model's own
name. The same name always returns the same object, so signals connected to it
stay connected, and handles survive recompiles.

.. code-block:: gdscript

   var j := arm.joint("joint4")
   print(j.position, j.velocity, j.limits)   # float for hinges and slides
   j.position = -1.2                          # a teleport of that joint

   var a := arm.actuator("actuator1")
   a.control = 0.4                            # applied from the next substep
   print(a.force, a.control_range)

   var hand := arm.body("hand")
   print(hand.global_transform, hand.linear_velocity, hand.mass)
   hand.apply_force(Vector3(0, 20, 0), hand.global_transform.origin)  # for the next tick

   print(arm.sensor("imu_acc").value)        # a sensor defined in the model (PackedFloat64Array)
   print(arm.site("tool_tip").global_transform)  # a site defined in the model

There are handles for bodies, joints, actuators, sites, sensors, geoms and
equality constraints. Positions and transforms are in Godot's world frame
(Y up).

**Arrays** read or write a whole instance at once, in the layout MuJoCo uses
when it loads the model alone:

.. code-block:: gdscript

   var q := arm.get_qpos()     # joint positions
   var v := arm.get_qvel()     # joint velocities, one per degree of freedom
   arm.set_ctrl(u)             # one control per actuator
   var s := arm.get_sensordata()

``MujocoJoint.qpos_address`` and ``dof_address`` index into these arrays.

1. MuJoCo's actuators
---------------------

The model defines its actuators: position servos (``<position kp=...>``),
velocity servos, motors, with gains and limits. This is the cheapest way to
hold joints and usually the most faithful to the real robot.

.. code-block:: gdscript

   arm.actuator("actuator1").control = 0.5   # a position servo: target angle
   arm.set_ctrl(targets)

You can also set controls without code: the **Control** section of the
inspector has a slider per actuator (``control/<name>`` properties), and an
``AnimationPlayer`` can animate them to drive a robot physically. The **Pose**
section (``pose/<joint>``) poses joints kinematically instead.

2. Scripts at the physics tick
------------------------------

Read the state in ``_physics_process``, compute, and set controls or forces. The
world steps on ``SceneTree.physics_frame``, before every node's
``_physics_process``, so scripts always see the state of the current tick.

A PD stance controller for the Go2, from the demo:

.. code-block:: gdscript

   func _physics_process(_delta: float) -> void:
       var q := go2.get_qpos()
       var v := go2.get_qvel()
       var torque := PackedFloat64Array()
       torque.resize(12)
       for i in 12:   # 7 values of free-joint position come first in qpos, 6 of velocity in qvel
           torque[i] = clampf(60.0 * (home[7 + i] - q[7 + i]) - 2.0 * v[6 + i], -23.7, 23.7)
       go2.set_ctrl(torque)

3. MujocoController: 500 Hz in GDScript
---------------------------------------

For fast loops, add a ``MujocoController`` as a child of the ``MujocoModel3D``
and override ``_substep``. It's called between MuJoCo substeps (MuJoCo's control
callback), after positions and velocities are computed and before integration,
so reads and writes act on that exact 2 ms step.

.. image:: ../img/station_controller.png
   :alt: A cart-pole balanced by a MujocoController
   :width: 640

The cart-pole in the showcase is balanced by this controller (LQR gains
computed from MuJoCo's own linearization):

.. code-block:: gdscript

   extends MujocoController

   const K := [-13.753, -99.454, -16.308, -21.637]  # cart x, pole angle, their rates

   func _init() -> void:
       thread_safe = true

   func _substep(model: MujocoModel3D, _dt: float) -> void:
       var q := model.get_qpos()
       var v := model.get_qvel()
       model.set_ctrl(PackedFloat64Array([-(K[0] * q[0] + K[1] * q[1] + K[2] * v[0] + K[3] * v[1])]))

Rules inside ``_substep``:

- Use only the model's handles and arrays. Don't touch the scene tree: the
  method can run on the physics thread or on MuJoCo's worker thread.
- Set ``thread_safe = true`` to promise that. With ``MujocoWorld.threaded`` on,
  controllers move to the worker thread only when every controller in the world
  is thread-safe; otherwise the world steps on the physics thread and warns.
- GDScript is fine for a few joints at 500 Hz (the cart-pole controller costs
  nothing measurable). Heavy controllers can implement the same virtual method
  in C++ or C#.
- Controllers run in tree order, only during real steps (not in the extra
  computations the world makes for write-back).

Torques without actuators
-------------------------

``set_generalized_forces(tau)`` applies forces directly to the instance's
degrees of freedom, in addition to actuators (MuJoCo's ``qfrc_applied``). It's
cleared every tick, so set it every tick, or every substep from a controller.

Kinematics and dynamics
-----------------------

Everything a model-based controller needs is available in GDScript, in the
instance's degrees of freedom and Godot's world frame:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Call
     - Returns
   * - ``body.get_jacobian(point)``, ``site.get_jacobian()``
     - ``{"linear", "angular", "columns"}``: two 3 x n row-major matrices
   * - ``get_mass_matrix()``
     - n x n joint-space inertia, row-major
   * - ``get_bias_forces()``
     - Coriolis, centrifugal and gravity forces
   * - ``inverse_dynamics(qacc)``
     - forces producing ``qacc`` in the current state, constraints included
   * - ``get_center_of_mass()``
     - the instance's center of mass

A computed-torque controller tracks any trajectory with two lines:

.. code-block:: gdscript

   func _substep(model: MujocoModel3D, dt: float) -> void:
       var a := desired_acceleration(model)   # feedforward + PD on the error
       model.set_generalized_forces(model.inverse_dynamics(a))

Damped least-squares inverse kinematics on a Jacobian is how the showcase's
weld station reaches its crate (``demo/stations/weld_station.gd``):

.. code-block:: gdscript

   var jac := arm.body("hand").get_jacobian(tip)
   # dq = J^T (J J^T + lambda I)^-1 * error, then u = q + dq on the position servos

Manual stepping
---------------

Set ``MujocoWorld.step_mode = STEP_MODE_MANUAL`` to advance MuJoCo only when you
call ``world.step(substeps)``: faster or slower than real time, or locked to
external code. ``save_state()`` and ``load_state()`` snapshot the whole world
for resets and rewinding.
