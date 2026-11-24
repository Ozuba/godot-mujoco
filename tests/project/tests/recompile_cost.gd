# Measures recompile time (world stats compile_time_msec) for typical worlds, and the cost of
# spawning a mirrored RigidBody3D.
extends TestCase

var world: MujocoWorld
var tick := 0
var r := {}
var stage := 0

func _add(path: String, pos: Vector3, kf := "") -> MujocoModel3D:
	var i := MujocoModel3D.new()
	i.model = load(path)
	i.keyframe = kf
	i.position = pos
	add_child(i)
	return i

func _ball(pos: Vector3) -> void:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	b.add_child(cs)
	b.position = pos
	add_child(b)

func _measure(label: String) -> void:
	# Average of several forced recompiles of the current world.
	var total := 0.0
	for k in 5:
		world.share_radius = 0.001 * (k + 1) # any world setting change that needs a recompile
		world.get_stats() # nothing compiles until asked
		get_child(get_child_count() - 1) # keep order
		var inst: MujocoModel3D = find_children("*", "MujocoModel3D", false, false)[0]
		inst.get_qpos() # compiles now
		total += float(world.get_stats()["compile_time_msec"])
	r[label] = snappedf(total / 5.0, 0.01)

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)

func _physics_process(_d: float) -> void:
	tick += 1
	match tick:
		2:
			_add(ModelsCommon.MODELS["panda"]["path"], Vector3(-1, 0, 0), "home")
		4:
			_measure("panda_ms")
			_add(ModelsCommon.MODELS["go2"]["path"], Vector3(1, 0, 0), "home")
		6:
			_measure("panda_go2_ms")
			for k in 20:
				_ball(Vector3(k * 0.3 - 3, 2, 2))
		8:
			_measure("panda_go2_20_mirrors_ms")
			for k in 200:
				var s := StaticBody3D.new()
				var c := CollisionShape3D.new()
				c.shape = BoxShape3D.new()
				s.add_child(c)
				s.position = Vector3(k % 20 - 10, 0.5, 5 + k / 20)
				add_child(s)
		10:
			_measure("panda_go2_20_mirrors_200_static_ms")
			r["recompiles_so_far"] = world.get_stats()["recompiles"]
		12:
			# One spawned ball at runtime: the recompile it triggers inside a normal tick.
			var before: int = world.get_stats()["recompiles"]
			_ball(Vector3(0, 3, 3))
			r["spawn_triggers_recompile"] = true
			r["_before"] = before
		14:
			r["spawn_recompile_ms"] = snappedf(float(world.get_stats()["compile_time_msec"]), 0.01)
			r["spawn_recompiles"] = int(world.get_stats()["recompiles"]) - int(r["_before"])
			r.erase("_before")
			r["step_time_usec_per_tick"] = world.get_stats()["step_time_usec"]
			finish(true, r)
