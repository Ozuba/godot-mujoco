# Balls thrown around robots stay above the floor (bug report: some balls spawned in the demo fell
# through it). The demo's setup: a 14 x 0.2 x 8 Godot floor, a Panda and a Go2, balls thrown from a
# camera position at 9 m/s and lobbed at the Go2.
# Thin floors (0.2 m) let 9 m/s balls tunnel even in Godot alone: --floor=<thickness> --ccd=0|1.
#   --coupling=0|1  --robots=0|1  --fast=0|1  --seed=<n>
extends TestCase

var world: MujocoWorld
var robots: Array[MujocoModel3D] = []
var balls: Array[RigidBody3D] = []
var tick := 0
var fell := []
var go2_home: PackedFloat64Array
var go2: MujocoModel3D

func _ready() -> void:
	seed(int(arg("seed", "3")))
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = BoxShape3D.new()
	var thick := float(arg("floor", "1.0"))
	fs.shape.size = Vector3(14, thick, 8)
	floor_body.add_child(fs)
	floor_body.position = Vector3(0, -thick / 2, 0)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.coupling = int(arg("coupling", "1"))
	add_child(world)
	if arg("robots", "1") == "1":
		var panda := MujocoModel3D.new()
		panda.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
		panda.keyframe = "home"
		add_child(panda)
		go2 = MujocoModel3D.new()
		go2.model = load("res://models/menagerie/unitree_go2/go2.mjcf")
		go2.keyframe = "home"
		go2.position = Vector3(3.2, 0, 0)
		add_child(go2)
		go2_home = go2.get_qpos()

func _ball(pos: Vector3, vel: Vector3, r: float, m: float) -> void:
	var b := RigidBody3D.new()
	b.mass = m
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = r
	b.add_child(cs)
	b.physics_material_override = PhysicsMaterial.new()
	b.physics_material_override.bounce = 0.4
	b.continuous_cd = arg("ccd", "1") == "1"
	b.position = pos
	b.linear_velocity = vel
	add_child(b)
	balls.append(b)

func _physics_process(_d: float) -> void:
	tick += 1
	if go2:
		var q := go2.get_qpos()
		var v := go2.get_qvel()
		var g := PackedFloat64Array()
		g.resize(12)
		for i in 12:
			g[i] = clampf(60.0 * (go2_home[7 + i] - q[7 + i]) - 2.0 * v[6 + i], -23.7, 23.7)
		go2.set_ctrl(g)
	if tick % 6 == 0 and tick < 900:
		if arg("fast", "1") == "1":
			# Clicked: from the camera, 9 m/s, at a point near a robot.
			var cam := Vector3(randf_range(-1, 1), 3.2, 5.5)
			var aim := Vector3(randf_range(-1.0, 4.0), randf_range(0.0, 0.6), randf_range(-0.8, 0.8))
			_ball(cam, (aim - cam).normalized() * 9.0, 0.09, 0.3)
		else:
			var a := randf() * TAU
			var from := Vector3(3.2 + cos(a) * 1.6, 1.0, sin(a) * 1.6)
			_ball(from, (Vector3(3.2, 0.3, 0) - from).normalized() * 3.2 + Vector3(0, 1.2, 0), 0.06, 0.12)
	for b in balls:
		var p := b.global_position if is_instance_valid(b) else Vector3()
		# Through the floor: below it while inside its footprint (rolling off the edge doesn't count).
		if is_instance_valid(b) and p.y < -0.25 and absf(p.x) < 6.8 and absf(p.z) < 3.8 and not fell.has(b.get_instance_id()):
			fell.append(b.get_instance_id())
			print("FELL t=%d pos=%s v=%s coupled_now=%d" % [tick, b.global_position, b.linear_velocity, world.get_stats()["coupled"]])
	if tick >= 1000:
		finish(fell.is_empty(), {"coupling": world.coupling, "balls": balls.size(), "fell": fell.size(),
			"couplings": world.get_stats()["couplings"]})
