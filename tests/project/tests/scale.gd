# Scale benchmark (DECISIONS.md D58): 8 Pandas and 2 Go2s under PD control, and 300 Godot balls
# raining onto them over the first seconds, with default settings. Reports the world's tick time
# (median, p95, worst), recompiles, couplings and mirrors, and checks that everything stays finite.
#   --threaded=0|1  --balls=<n>
extends TestCase

var world: MujocoWorld
var robots: Array[MujocoModel3D] = []
var homes: Array[PackedFloat64Array] = []
var balls: Array[RigidBody3D] = []
var n_balls := 300
var tick := 0
var ticks: Array[float] = []
var steps: Array[float] = []
var max_coupled := 0

func _ready() -> void:
	n_balls = int(arg("balls", "300"))
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = BoxShape3D.new()
	fs.shape.size = Vector3(14, 0.2, 14)
	fs.position = Vector3(0, -0.1, 0)
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	var panda: MujocoModel = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	var go2: MujocoModel = load("res://models/menagerie/unitree_go2/scene.mjcf")
	for i in 10:
		var r := MujocoModel3D.new()
		r.model = panda if i < 8 else go2
		r.keyframe = "home"
		r.position = Vector3((i % 5) * 2.0 - 4.0, 0, (i / 5) * 3.0 - 1.5)
		add_child(r)
		robots.append(r)
	for r in robots:
		homes.append(r.get_ctrl() if r.model == panda else r.get_qpos())

func _spawn_ball() -> void:
	var b := RigidBody3D.new()
	b.mass = 0.2
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = 0.05
	b.add_child(cs)
	b.position = Vector3(randf_range(-5, 5), randf_range(1.5, 3.0), randf_range(-2.5, 2.5))
	add_child(b)
	balls.append(b)

func _physics_process(_d: float) -> void:
	tick += 1
	if balls.size() < n_balls:
		for k in 5:
			if balls.size() < n_balls:
				_spawn_ball()
	for i in robots.size():
		var r := robots[i]
		if i < 8:
			r.set_ctrl(homes[i])
		else:
			var q := r.get_qpos()
			var v := r.get_qvel()
			var g := PackedFloat64Array()
			g.resize(12)
			for j in 12:
				g[j] = clampf(60.0 * (homes[i][7 + j] - q[7 + j]) - 2.0 * v[6 + j], -23.7, 23.7)
			r.set_ctrl(g)
	var s := world.get_stats()
	max_coupled = maxi(max_coupled, int(s["coupled"]))
	if tick > 90:
		ticks.append(float(s["tick_time_usec"]))
		steps.append(float(s["step_time_usec"]))
	if tick >= 690:
		var finite := true
		for r in robots:
			for x in r.get_qpos():
				finite = finite and not (is_nan(x) or is_inf(x))
		ticks.sort()
		steps.sort()
		var med := ticks[ticks.size() / 2]
		var p95 := ticks[int(ticks.size() * 0.95)]
		var go2_ok := true
		for i in range(8, 10):
			go2_ok = go2_ok and robots[i].body("base").global_transform.origin.y > 0.15
		finish(finite, {"threaded": world.threaded, "balls": balls.size(), "tick_median_us": med, "tick_p95_us": p95,
			"tick_max_us": ticks[-1], "step_median_us": steps[steps.size() / 2], "recompiles": s["recompiles"],
			"mirrors": s["mirrors"], "max_coupled": max_coupled, "couplings": s["couplings"], "contacts": s["contacts"],
			"finite": finite, "go2_standing": go2_ok, "physics_process_ms": Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1000.0})
