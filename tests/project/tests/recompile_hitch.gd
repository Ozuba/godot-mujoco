# SPEC §6.5 targets: a recompile (Panda + Go2 world) causes no frame hitch with background
# recompiles; spawning mirrored bodies (pool) costs well under a millisecond each.
# --sync=1 runs the same with background_recompile off, for comparison.
extends TestCase

var world: MujocoWorld
var shelf: StaticBody3D
var tick := 0
var last_usec := 0
var phase := "warmup"
var worst := {}
var rec0 := 0
var spawn_tick := -1

func _ready() -> void:
	world = MujocoWorld.new()
	world.background_recompile = arg("sync", "0") != "1"
	add_child(world)
	for key in ["panda", "go2"]:
		var i := MujocoModel3D.new()
		i.name = key
		i.model = load(ModelsCommon.MODELS[key]["path"])
		i.keyframe = "home"
		i.position = ModelsCommon.MODELS[key]["pos"]
		add_child(i)
	shelf = StaticBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	shelf.add_child(cs)
	shelf.position = Vector3(0, 0.5, 3)
	add_child(shelf)

func _physics_process(_d: float) -> void:
	tick += 1
	var now := Time.get_ticks_usec()
	if last_usec > 0:
		worst[phase] = maxf(worst.get(phase, 0.0), (now - last_usec) / 1000.0)
	last_usec = now
	var s := world.get_stats()
	match phase:
		"warmup":
			if tick == 30:
				phase = "steady"
		"steady":
			if tick == 90:
				rec0 = s["recompiles"]
				phase = "recompile"
				shelf.position.x += 1.0 # moving shared geometry: a full recompile of both robots
		"recompile":
			# Until the new model is swapped in (background compiles span many fast fixed-fps ticks).
			if int(s["recompiles"]) > rec0 and not s["compiling"]:
				r_compile = s["compile_time_msec"]
				phase = "spawn10"
				spawn_tick = tick
				for k in 10:
					var b := RigidBody3D.new()
					var c := CollisionShape3D.new()
					c.shape = SphereShape3D.new()
					b.add_child(c)
					b.position = Vector3(k * 0.3, 2, 2)
					add_child(b)
			elif tick > 20000:
				finish(false, {"error": "recompile never finished"})
		"spawn10":
			if tick == spawn_tick + 3:
				var background: bool = world.background_recompile
				finish(int(s["recompiles"]) == rec0 + 1 and (not background or worst["recompile"] < 4.0 * maxf(worst["steady"], 5.0)), {
					"background": background, "worst_steady_frame_ms": snappedf(worst["steady"], 0.01),
					"worst_frame_during_recompile_ms": snappedf(worst["recompile"], 0.01),
					"worst_frame_spawning_10_ms": snappedf(worst["spawn10"], 0.01),
					"compile_ms": r_compile, "recompiles": int(s["recompiles"]) - rec0, "mirror_pool_assignments": s["mirror_pool_assignments"]})

var r_compile := 0.0
