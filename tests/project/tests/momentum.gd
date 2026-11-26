# Behaviour check of the handover paths (DECISIONS.md D54): in zero gravity a spinning L-shaped Godot
# body (offset center of mass, non-diagonal inertia) hits a free 2 kg MuJoCo box off-centre. Total
# linear and angular momentum about the origin, computed from each engine's own state, must be
# conserved. --mode=couple: reaction coupling resolves the contact. --mode=adopt: the body is adopted
# by MuJoCo first and released before measuring, so its mass properties in MuJoCo are what's tested.
# The contact starts at tick ~22. Couple mode compares two ticks after the contact ends; adopt mode releases at tick 60
# (after the contact) and compares two ticks later. --threaded=1 too.
extends TestCase

const BOX := """
<mujoco><worldbody>
  <body name="box" pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="2"/></body>
</worldbody></mujoco>
"""
const BOX_I := 2.0 / 12.0 * (0.2 * 0.2 + 0.2 * 0.2) # cube: isotropic

var world: MujocoWorld
var box: MujocoModel3D
var body: RigidBody3D
var tick := 0
var mode := "couple"
var P0 := Vector3()
var L0 := Vector3()
var last_box_v := Vector3()
var settled := 0

func _ready() -> void:
	mode = arg("mode", "couple")
	PhysicsServer3D.area_set_param(get_viewport().find_world_3d().space, PhysicsServer3D.AREA_PARAM_GRAVITY, 0.0)
	world = MujocoWorld.new()
	world.custom_gravity = true
	world.gravity = Vector3.ZERO
	world.release_speed = 0.0 # adopt mode: released explicitly, never by the volume
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	box = MujocoModel3D.new()
	box.model = MujocoModel.from_string(BOX)
	if mode == "adopt":
		box.interaction_radius = 0.001 # compiles adoption slots; the body is adopted explicitly
	add_child(box)
	body = RigidBody3D.new()
	body.mass = 1.3
	for spec in [[Vector3(0.24, 0.06, 0.06), Vector3(0.0, 0.0, 0.0)], [Vector3(0.06, 0.18, 0.06), Vector3(-0.09, 0.12, 0.0)]]:
		var cs := CollisionShape3D.new()
		cs.shape = BoxShape3D.new()
		cs.shape.size = spec[0]
		cs.position = spec[1]
		body.add_child(cs)
	for p in ["linear_damp", "angular_damp"]:
		body.set(p + "_mode", RigidBody3D.DAMP_MODE_REPLACE)
		body.set(p, 0.0)
	body.position = Vector3(-0.8, 1.07 + float(arg("dy", "0")), 0.02) # off-centre: the hit spins both bodies
	body.linear_velocity = Vector3(1.5, 0, 0)
	body.angular_velocity = Vector3(float(arg("wx", "0")), float(arg("wy", "0")), float(arg("wz", "0")))
	# No initial spin: Godot integrates rotation without gyroscopic terms, so a tumbling asymmetric
	# body doesn't conserve angular momentum even alone (~1e-3 over this run). The check is made
	# right after the contact, before that drift builds up.
	add_child(body)

# Linear momentum and angular momentum about the world origin of the Godot body, from Godot's state.
func _godot_momentum(st: PhysicsDirectBodyState3D) -> Array:
	var m := 1.0 / st.inverse_mass
	var I := st.inverse_inertia_tensor.inverse()
	var com := st.transform.origin + st.center_of_mass
	var v := st.linear_velocity
	return [m * v, I * st.angular_velocity + com.cross(m * v)]

func _box_momentum() -> Array:
	var b := box.body("box")
	var com: Vector3 = b.global_transform.origin
	var v: Vector3 = b.linear_velocity
	return [2.0 * v, BOX_I * b.angular_velocity + com.cross(2.0 * v)]

func _physics_process(_d: float) -> void:
	tick += 1
	var st := PhysicsServer3D.body_get_direct_state(body.get_rid())
	if tick == 2:
		var g := _godot_momentum(st)
		var bx := _box_momentum()
		P0 = g[0] + bx[0]
		L0 = g[1] + bx[1]
		if mode == "adopt":
			world.adopt(body)
	if mode == "adopt" and tick == int(arg("release", "60")):
		world.adoptable_layers = 0 # still touching the box: don't let the volume take it back
		world.release(body)
	# Couple: right after the contact, before Godot's own drift (see above) builds up: two ticks
	# after the box's velocity stops changing. The drift then grows about 7e-5 per tick.
	if mode == "couple":
		var v: Vector3 = box.body("box").linear_velocity
		settled = settled + 1 if v.length() > 0.05 and v.distance_to(last_box_v) < 1e-6 else 0
		last_box_v = v
		if settled < 2 and tick < 120:
			return
	elif tick < int(arg("release", "60")) + 2:
		return
	var g := _godot_momentum(st)
	var bx := _box_momentum()
	var P: Vector3 = g[0] + bx[0]
	var L: Vector3 = g[1] + bx[1]
	var hit: bool = (bx[0] as Vector3).length() > 0.05
	var p_err := (P - P0).length() / P0.length()
	var l_err := (L - L0).length() / L0.length()
	var r := {"mode": mode, "hit": hit, "box_v": box.body("box").linear_velocity, "box_w": box.body("box").angular_velocity,
		"linear_rel_error": p_err, "angular_rel_error": l_err, "couplings": world.get_stats()["couplings"],
		"adoptions": world.get_stats()["adoptions"], "L0": L0, "L": L, "measured_tick": tick}
	# Godot stores velocities and the inertia in single precision.
	finish(hit and p_err < 1e-4 and l_err < 1e-3 and (world.get_stats()["couplings"] > 0 if mode == "couple" else world.get_stats()["adoptions"] > 0), r)
