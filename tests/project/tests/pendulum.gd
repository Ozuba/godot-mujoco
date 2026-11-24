# SPEC §13 M1: a simple pendulum's period is within 0.5% of the analytic small-angle value.
extends TestCase

const L := 1.0
const MASS := 1.0
const I_CM := 1e-6
const THETA0 := 0.05

const XML := """
<mujoco model="pendulum">
  <worldbody>
    <body name="bob" pos="0 0 0">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0"/>
      <inertial pos="0 0 -%f" mass="%f" diaginertia="%.9f %.9f %.9f"/>
      <geom type="capsule" fromto="0 0 0 0 0 -%f" size="0.01" contype="0" conaffinity="0" mass="0"/>
      <geom type="sphere" pos="0 0 -%f" size="0.05" contype="0" conaffinity="0" mass="0"/>
    </body>
  </worldbody>
</mujoco>
"""

var inst: MujocoModel3D
var world: MujocoWorld
var joint: MujocoJoint
var prev := 0.0
var crossings: Array[float] = []
var t := 0.0

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.model = MujocoModel.from_string(XML % [L, MASS, I_CM, I_CM, I_CM, L, L])
	inst.initial_joint_positions = {"hinge": THETA0}
	add_child(inst)
	joint = inst.joint("hinge")
	prev = joint.position

func _physics_process(_delta: float) -> void:
	if not joint.is_valid():
		finish(false, {"error": "joint handle invalid"})
		return
	var sim: float = world.get_sim_time()
	var x: float = joint.position
	# Upward zero crossings, linearly interpolated in MuJoCo time.
	if prev < 0.0 and x >= 0.0:
		crossings.append(t + (sim - t) * (-prev) / (x - prev))
	prev = x
	t = sim
	if crossings.size() >= 11:
		var g: float = ProjectSettings.get_setting("physics/3d/default_gravity")
		var analytic := TAU * sqrt((I_CM + MASS * L * L) / (MASS * g * L))
		var measured := (crossings[-1] - crossings[0]) / (crossings.size() - 1)
		var err := absf(measured - analytic) / analytic
		finish(err < 0.005, {"period": measured, "analytic": analytic, "rel_error": err, "periods": crossings.size() - 1})
	elif sim > 60.0:
		finish(false, {"error": "no oscillation", "crossings": crossings.size()})
