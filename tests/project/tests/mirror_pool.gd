# SPEC §7.3 mirror pool: bodies spawned at runtime are mirrored from pool spares without recompiling,
# collide in MuJoCo, return their spares when freed; an exhausted pool recompiles once.
extends TestCase

const BOX := """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="box" pos="0 0 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var door: AnimatableBody3D
var spawned: Array[Node3D] = []
var tick := 0
var r := {}
var ok := true
var rec := 0
var box_start := Vector3()

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _rigid(shape: Shape3D, pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = shape
	b.add_child(cs)
	b.position = pos
	b.freeze = true # stays put; only its mirror matters here
	add_child(b)
	spawned.append(b)
	return b

func _ready() -> void:
	world = MujocoWorld.new()
	world.mirror_pool = {"box": 4, "sphere": 16, "capsule": 2, "cylinder": 2}
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Crate"
	inst.model = MujocoModel.from_string(BOX)
	add_child(inst)

func _physics_process(delta: float) -> void:
	tick += 1
	if door:
		door.position.x += 0.5 * delta
	match tick:
		5:
			rec = world.get_stats()["recompiles"]
			box_start = inst.body("box").global_transform.origin
			# Spawned at runtime: an AnimatableBody3D door (box spare) sliding into the MuJoCo box, plus
			# a sphere, a capsule and a cylinder. (A convex shape comes last: it schedules a recompile, D64.)
			door = AnimatableBody3D.new()
			var dcs := CollisionShape3D.new()
			var ds := BoxShape3D.new()
			ds.size = Vector3(0.1, 1.0, 1.2)
			dcs.shape = ds
			door.add_child(dcs)
			door.position = Vector3(-0.8, 0.5, 0)
			add_child(door)
			_rigid(SphereShape3D.new(), Vector3(3, 1, 0))
			_rigid(CapsuleShape3D.new(), Vector3(4, 1, 0))
			_rigid(CylinderShape3D.new(), Vector3(5, 1, 0))
		7:
			var s := world.get_stats()
			check("spawn_no_recompile", int(s["recompiles"]) == rec, int(s["recompiles"]) - rec)
			check("spawned_mirrors", int(s["mirrors"]) == 4, s["mirrors"])
			check("pool_assignments", int(s["mirror_pool_assignments"]) == 4, s["mirror_pool_assignments"])
		200:
			var pushed: float = inst.body("box").global_transform.origin.x - box_start.x
			check("spawned_door_pushes", pushed > 0.5, pushed)
			var free_before: int = world.get_stats()["mirror_pool_free"]
			for b in spawned:
				b.queue_free()
			spawned.clear()
			r["_free_before"] = free_before
		202:
			var s := world.get_stats()
			check("freed_returned_to_pool", int(s["mirror_pool_free"]) == int(r["_free_before"]) + 3, [r["_free_before"], s["mirror_pool_free"]])
			check("free_no_recompile", int(s["recompiles"]) == rec, int(s["recompiles"]) - rec)
			r.erase("_free_before")
			# Exhaust the box spares (4, one used by the door): 5 more boxes.
			for k in 5:
				_rigid(BoxShape3D.new(), Vector3(k, 3, 3))
		230:
			var s := world.get_stats()
			check("exhausted_pool_recompiles_once", int(s["recompiles"]) == rec + 1, int(s["recompiles"]) - rec)
			check("all_mirrored_after_recompile", int(s["mirrors"]) == 6, s["mirrors"]) # door + 5 boxes
			# A convex shape: its bounding box from the pool at once, its exact shape after one background recompile.
			var cv := ConvexPolygonShape3D.new()
			cv.points = PackedVector3Array([Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1)])
			_rigid(cv, Vector3(6, 1, 0))
		232:
			var s := world.get_stats()
			check("convex_mirrored_from_pool", int(s["mirrors"]) == 7, s["mirrors"])
		_:
			if tick > 232 and not r.has("convex_exact_recompile"):
				var s := world.get_stats()
				if int(s["recompiles"]) == rec + 2 and not s["compiling"]:
					check("convex_exact_recompile", int(s["mirrors"]) == 7, int(s["recompiles"]) - rec)
					finish(ok, r)
				elif tick > 1500:
					check("convex_exact_recompile", false, int(s["recompiles"]) - rec)
					finish(ok, r)
