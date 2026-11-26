# Contact metadata on Godot bodies (DECISIONS.md D65): torsional and rolling friction reach MuJoCo
# contacts on every path a Godot body takes into MuJoCo. Each case runs with and without metadata;
# the ball's own geom always has condim 3, so torsional or rolling friction can only come from the
# Godot body (MuJoCo uses the larger condim and friction of the two geoms).
#   --case=static_roll:  a MuJoCo ball rolls on a Godot StaticBody3D floor (shared static geometry)
#   --case=static_spin:  a MuJoCo ball spins about the vertical on that floor
#   --case=mirror_roll:  a MuJoCo ball rolls on an AnimatableBody3D added at runtime (pool mirror)
#   --case=coupled_spin: a Godot ball spins on a heavy free MuJoCo slab (reaction coupling)
#   --case=adopted_spin: the same with the slab's interaction volume, so the ball is adopted
#   --meta=1|0           set mujoco_condim / mujoco_friction on the Godot body or not
#   --bad=1              set invalid metadata instead (must be ignored: behaves like --meta=0)
#   --bounce=B           static cases: the floor's PhysicsMaterial.bounce (bouncy bodies get contact
#                        priority 1, so their parameters, metadata included, win outright)
extends TestCase

const BALL := """
<mujoco><worldbody>
  <body name="ball" pos="0 0 %f"><freejoint/><geom type="sphere" size="0.05" mass="0.2" condim="3"/></body>
</worldbody></mujoco>
"""
const SLAB := """
<mujoco><worldbody>
  <body name="slab" pos="0 0 0.05"><freejoint/><geom type="box" size="0.6 0.6 0.05" mass="50" condim="3"/></body>
</worldbody></mujoco>
"""
const ROLL_SPEED := 2.0 # m/s
const SPIN_SPEED := 20.0 # rad/s

var case_name := ""
var meta := false
var bad := false
var world: MujocoWorld
var mj: MujocoModel3D
var godot_ball: RigidBody3D
var tick := 0
var start_tick := 30 # the ball has settled by then
var measure_ticks := 60 # 1 s at 60 Hz
var start_speed := 0.0
var yaw := 0.0 # unwrapped spin angle of the Godot ball about the vertical, from its physics state
var prev_yaw_raw := 0.0
var yaw_rate := 0.0

func _ready() -> void:
	case_name = arg("case", "static_roll")
	meta = arg("meta", "1") == "1"
	bad = arg("bad", "0") == "1"
	world = MujocoWorld.new()
	add_child(world)
	match case_name:
		"static_roll", "static_spin":
			var floor_body := _box_body(StaticBody3D.new(), Vector3(8, 0.2, 8), Vector3(0, -0.1, 0))
			if float(arg("bounce", "0")) > 0:
				floor_body.physics_material_override = PhysicsMaterial.new()
				floor_body.physics_material_override.bounce = float(arg("bounce", "0"))
			_tag(floor_body, case_name == "static_roll")
			add_child(floor_body)
			_add_mujoco_ball(0.06)
		"mirror_roll":
			# A static floor far below catches the ball if the platform isn't mirrored (then the test fails).
			add_child(_box_body(StaticBody3D.new(), Vector3(8, 0.2, 8), Vector3(0, -2.1, 0)))
			_add_mujoco_ball(0.06)
		"coupled_spin", "adopted_spin":
			add_child(_box_body(StaticBody3D.new(), Vector3(8, 0.2, 8), Vector3(0, -0.1, 0)))
			mj = MujocoModel3D.new()
			mj.model = MujocoModel.from_string(SLAB)
			if case_name == "adopted_spin":
				mj.interaction_radius = 0.5
			add_child(mj)
			godot_ball = RigidBody3D.new()
			godot_ball.mass = 0.2
			godot_ball.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
			godot_ball.angular_damp = 0.0
			godot_ball.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
			godot_ball.linear_damp = 0.0
			var cs := CollisionShape3D.new()
			cs.shape = SphereShape3D.new()
			cs.shape.radius = 0.05
			godot_ball.add_child(cs)
			# Coupled: resting on the slab. Adopted: dropped, spinning, from outside the slab's interaction
			# volume (its bounding sphere, about 0.85 m, plus 0.5 m), so the spin is handed over to MuJoCo
			# at adoption: once adopted, the body is frozen and its own velocity can't be set.
			godot_ball.position = Vector3(0, 2.0 if case_name == "adopted_spin" else 0.1 + 0.051, 0)
			if case_name == "adopted_spin":
				start_tick = 1
				measure_ticks = 120
			_tag(godot_ball, false)
			add_child(godot_ball)
		_:
			finish(false, {"error": "unknown case " + case_name})

func _box_body(body: PhysicsBody3D, size: Vector3, pos: Vector3) -> PhysicsBody3D:
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	cs.shape.size = size
	body.add_child(cs)
	body.position = pos
	return body

# Rolling friction for roll cases (condim 6), torsional for spin cases (condim 4).
func _tag(body: Node, rolling: bool) -> void:
	if bad:
		body.set_meta("mujoco_condim", 5) # not 1, 3, 4 or 6
		body.set_meta("mujoco_friction", "sticky") # not a number or Vector3
	elif meta:
		body.set_meta("mujoco_condim", 6 if rolling else 4)
		body.set_meta("mujoco_friction", Vector3(1.0, 0.0 if rolling else 0.02, 0.02 if rolling else 0.0))

func _add_mujoco_ball(z: float) -> void:
	mj = MujocoModel3D.new()
	mj.model = MujocoModel.from_string(BALL % z)
	add_child(mj)

func _physics_process(_d: float) -> void:
	tick += 1
	if case_name == "mirror_roll" and tick == 1:
		# Added after the first compile: mirrored from the pool at runtime (_assign_pool_mirror).
		var platform := _box_body(AnimatableBody3D.new(), Vector3(8, 0.2, 8), Vector3(0, -0.1, 0))
		platform.sync_to_physics = false
		_tag(platform, true)
		add_child(platform)
	if tick == start_tick:
		_start()
	elif tick == start_tick + measure_ticks:
		_report()
	if godot_ball:
		# The physics server's transform is current whether the ball is free, coupled or adopted (frozen).
		var t: Transform3D = PhysicsServer3D.body_get_state(godot_ball.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM)
		var raw := t.basis.get_euler().y
		yaw_rate = wrapf(raw - prev_yaw_raw, -PI, PI) * Engine.physics_ticks_per_second
		prev_yaw_raw = raw

func _start() -> void:
	if godot_ball:
		godot_ball.angular_velocity = Vector3(0, SPIN_SPEED, 0)
		start_speed = SPIN_SPEED
		return
	var b := mj.body("ball")
	if case_name.ends_with("_roll"):
		# Rolling without slipping along +x: angular velocity about -z, v / r.
		b.linear_velocity = Vector3(ROLL_SPEED, 0, 0)
		b.angular_velocity = Vector3(0, 0, -ROLL_SPEED / 0.05)
		start_speed = ROLL_SPEED
	else:
		b.angular_velocity = Vector3(0, SPIN_SPEED, 0)
		start_speed = SPIN_SPEED

# Current speed: linear for rolling, spin about the vertical for spinning.
func _speed() -> float:
	if godot_ball:
		# A frozen (adopted) body has no velocity of its own: use the spin rate of its physics transform.
		return absf(yaw_rate) if godot_ball.freeze else absf(godot_ball.angular_velocity.y)
	var b := mj.body("ball")
	return Vector2(b.linear_velocity.x, b.linear_velocity.z).length() if case_name.ends_with("_roll") else absf(b.angular_velocity.y)

func _report() -> void:
	var fraction := _speed() / start_speed
	var height := godot_ball.global_position.y if godot_ball else mj.body("ball").global_transform.origin.y
	var on_surface := height > 0.0 # the mirror case's fallback floor is 2 m lower
	var stats := world.get_stats()
	var with_friction := meta and not bad
	# With metadata the extra friction stops most of the motion within 1 s; without it, almost none is lost.
	var ok := on_surface and (fraction < 0.3 if with_friction else fraction > 0.7)
	# The path under test must actually have been taken.
	if case_name == "adopted_spin":
		ok = ok and int(stats["adoptions"]) > 0
	elif case_name == "coupled_spin":
		ok = ok and int(stats["couplings"]) > 0
	finish(ok, {"case": case_name, "meta": meta, "bad": bad, "speed_fraction": fraction, "height": height,
		"adoptions": stats.get("adoptions", 0), "couplings": stats.get("couplings", 0)})
