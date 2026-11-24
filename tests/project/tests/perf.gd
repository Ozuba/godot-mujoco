# SPEC §11.1 performance targets, on one core:
#   a 7-joint arm with a gripper and ~50 shared static geoms: < 0.5 ms per tick (60 Hz, 2 ms substeps), sync included;
#   a ~30-joint humanoid on terrain: < 2 ms per tick;
#   sync overhead < 0.1 ms per 10 bodies.
# --scene=arm|humanoid
extends TestCase

var world: MujocoWorld
var inst: MujocoModel3D
var tick := 0
var tick_us: Array[float] = []
var step_us: Array[float] = []
var sync_us: Array[float] = []

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	if arg("scene", "arm") == "arm":
		inst.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
		inst.keyframe = "home"
		inst.interaction_radius = 0.05 # include the adoption query in the measured tick
		add_child(inst)
		for k in 50: # ~50 shared static geoms around the arm: a table and clutter
			var b := StaticBody3D.new()
			var cs := CollisionShape3D.new()
			cs.shape = BoxShape3D.new()
			cs.shape.size = Vector3(0.1, 0.1, 0.1)
			b.add_child(cs)
			b.position = Vector3(cos(k * 0.4) * (1.0 + k * 0.02), 0.05, sin(k * 0.4) * (1.0 + k * 0.02))
			add_child(b)
	else:
		inst.model = load("res://models/humanoid/humanoid.mjcf")
		inst.position = Vector3(0, 0.1, 0)
		add_child(inst)
		var hm := HeightMapShape3D.new() # terrain: 64 x 64 bumps
		hm.map_width = 64
		hm.map_depth = 64
		var data := PackedFloat32Array()
		for z in 64:
			for x in 64:
				data.append(0.05 * sin(x * 0.5) * cos(z * 0.5))
		hm.map_data = data
		var t := StaticBody3D.new()
		var tcs := CollisionShape3D.new()
		tcs.shape = hm
		t.add_child(tcs)
		t.scale = Vector3(0.25, 1, 0.25)
		add_child(t)

func _physics_process(_d: float) -> void:
	tick += 1
	var s := world.get_stats()
	if tick > 60 and not s["compiling"]:
		tick_us.append(s["tick_time_usec"])
		step_us.append(s["step_time_usec"])
		sync_us.append(s["sync_time_usec"])
	if tick_us.size() >= 600:
		tick_us.sort()
		step_us.sort()
		sync_us.sort()
		var med := func(a: Array[float]) -> float: return a[a.size() / 2]
		var p95 := func(a: Array[float]) -> float: return a[int(a.size() * 0.95)]
		var bodies: int = world.get_stats()["proxies"]
		var arm := arg("scene", "arm") == "arm"
		var limit := 500.0 if arm else 2000.0
		var sync_per_10: float = med.call(sync_us) / maxf(bodies, 1) * 10.0
		finish(med.call(tick_us) < limit and sync_per_10 < 100.0, {
			"scene": arg("scene", "arm"), "median_tick_us": med.call(tick_us), "p95_tick_us": p95.call(tick_us),
			"median_step_us": med.call(step_us), "median_sync_us": med.call(sync_us), "bodies": bodies,
			"sync_us_per_10_bodies": sync_per_10, "target_us": limit, "nv": inst.get_qvel().size(),
			"shared_geoms": world.get_stats()["shared_static_geoms"], "contacts": world.get_stats()["contacts"]})
