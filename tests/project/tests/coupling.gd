# Reaction coupling (DECISIONS.md D53): in zero gravity a Godot ball at 2 m/s hits a free MuJoCo box.
# With coupling = REACTION, total momentum across the two engines is conserved and no energy is
# created; KINEMATIC (each engine sees the other's body as infinitely heavy) is reported for comparison.
#   --coupling=0|1  --threaded=0|1  --ball_mass=<kg>  --box_mass=<kg>
extends TestCase

const BOX := """
<mujoco><worldbody>
  <body name="box" pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="%f"/></body>
</worldbody></mujoco>
"""

var world: MujocoWorld
var box: MujocoModel3D
var ball: RigidBody3D
var tick := 0
var p0 := 0.0
var max_impulse := 0.0
var ball_mass := 1.0
var box_mass := 2.0

func _ready() -> void:
	PhysicsServer3D.area_set_param(get_viewport().find_world_3d().space, PhysicsServer3D.AREA_PARAM_GRAVITY, 0.0)
	ball_mass = float(arg("ball_mass", "1"))
	box_mass = float(arg("box_mass", "2"))
	world = MujocoWorld.new()
	world.custom_gravity = true
	world.gravity = Vector3.ZERO
	world.coupling = int(arg("coupling", "1"))
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	box = MujocoModel3D.new()
	box.model = MujocoModel.from_string(BOX % box_mass)
	add_child(box)
	ball = RigidBody3D.new()
	ball.mass = ball_mass
	ball.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	ball.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	ball.linear_damp = 0.0
	ball.angular_damp = 0.0
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = 0.05
	ball.add_child(cs)
	ball.position = Vector3(-1.0, 1.0, 0.0)
	ball.linear_velocity = Vector3(2.0, 0, 0)
	add_child(ball)
	p0 = ball.mass * 2.0

func _physics_process(_d: float) -> void:
	tick += 1
	max_impulse = maxf(max_impulse, (world.get_stats()["coupling_impulse"] as Vector3).length())
	if tick < 90:
		return
	var vb: Vector3 = box.body("box").linear_velocity
	var p := ball.mass * ball.linear_velocity + box_mass * vb
	var err := (p - Vector3(p0, 0, 0)).length() / p0
	var e0 := 0.5 * ball.mass * 4.0
	var e1 := 0.5 * ball.mass * ball.linear_velocity.length_squared() + 0.5 * box_mass * vb.length_squared()
	var hit: bool = vb.x > 0.01 # the box was hit
	var r := {"coupling": world.coupling, "threaded": world.threaded, "ball_mass": ball_mass, "box_mass": box_mass,
		"ball_v": ball.linear_velocity.x, "box_v": vb.x, "momentum_after": p.x, "momentum_rel_error": err,
		"energy_ratio": e1 / e0, "couplings": world.get_stats()["couplings"], "max_impulse": max_impulse}
	# Reaction: momentum conserved (MuJoCo's internal contact, float32 Godot velocities) and no
	# energy created. Kinematic: reported only.
	finish(hit and (err < 1e-4 and e1 <= e0 * 1.001 if world.coupling == 1 else true), r)
