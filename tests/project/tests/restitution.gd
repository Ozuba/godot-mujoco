# Godot's PhysicsMaterial.bounce in MuJoCo contacts (DECISIONS.md D56). A ball is dropped from 1 m
# and the rebound apex is compared with the drop height (restitution e gives about e^2).
#   --case=mujoco_ball: a MuJoCo ball onto a Godot floor with bounce B (shared static geometry)
#   --case=godot_ball:  a Godot ball with bounce B onto a heavy free MuJoCo slab (reaction coupling)
#   --case=godot_ref:   a Godot ball with bounce B onto a Godot floor (Godot's own result)
#   --bounce=B
extends TestCase

const BALL := """
<mujoco><worldbody>
  <body name="ball" pos="0 0 1.05"><freejoint/><geom type="sphere" size="0.05" mass="0.2"/></body>
</worldbody></mujoco>
"""
const SLAB := """
<mujoco><worldbody>
  <body name="slab" pos="0 0 0.05"><freejoint/><geom type="box" size="0.5 0.5 0.05" mass="50"/></body>
</worldbody></mujoco>
"""

var world: MujocoWorld
var case_name := ""
var bounce := 0.0
var mj: MujocoModel3D
var ball: RigidBody3D
var tick := 0
var surface := 0.0 # top of what the ball lands on
var landed := false
var apex := -INF # the ball can turn upwards while still slightly in contact (below the surface)
var prev_y := 99.0

func _ready() -> void:
	case_name = arg("case", "mujoco_ball")
	bounce = float(arg("bounce", "0.8"))
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = BoxShape3D.new()
	fs.shape.size = Vector3(4, 0.2, 4)
	fs.position = Vector3(0, -0.1, 0)
	floor_body.add_child(fs)
	if case_name != "godot_ball":
		floor_body.physics_material_override = PhysicsMaterial.new()
		floor_body.physics_material_override.bounce = bounce if case_name == "mujoco_ball" else 0.0
	add_child(floor_body)
	world = MujocoWorld.new()
	add_child(world)
	if case_name == "mujoco_ball":
		mj = MujocoModel3D.new()
		mj.model = MujocoModel.from_string(BALL)
		add_child(mj)
		return
	if case_name == "godot_ball":
		mj = MujocoModel3D.new()
		mj.model = MujocoModel.from_string(SLAB)
		add_child(mj)
		surface = 0.1
	ball = RigidBody3D.new()
	ball.mass = 0.2
	ball.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	ball.linear_damp = 0.0
	ball.physics_material_override = PhysicsMaterial.new()
	ball.physics_material_override.bounce = bounce
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = 0.05
	ball.add_child(cs)
	ball.position = Vector3(0, surface + 1.05, 0)
	add_child(ball)

func _ball_y() -> float:
	return mj.body("ball").global_transform.origin.y if case_name == "mujoco_ball" else ball.global_position.y

func _physics_process(_d: float) -> void:
	tick += 1
	var y := _ball_y() - 0.05 - surface # height of the ball's bottom above the surface
	# The impact can fall within one tick: detect the bounce by the height turning upwards.
	if not landed and tick > 2 and y > prev_y:
		landed = true
	if landed:
		if y >= apex:
			apex = y
		else:
			_report()
			return
	prev_y = y
	if tick > 300:
		_report()

func _report() -> void:
	var ratio := maxf(apex, 0.0) / 1.0
	# MuJoCo contacts cap restitution at ~0.68 (rebound 0.46; DECISIONS.md D56); Godot's own result
	# (godot_ref) is the reference and always passes.
	var expected := minf(bounce * bounce, 0.46)
	var ok := case_name == "godot_ref" or absf(ratio - expected) < 0.06
	finish(ok, {"case": case_name, "bounce": bounce, "rebound_ratio": ratio, "expected_e2": bounce * bounce, "expected": expected,
		"couplings": world.get_stats()["couplings"]})
