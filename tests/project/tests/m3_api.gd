# M3 shape mapping and change tracking (SPEC §6.4): every shared shape type, height maps, world
# boundaries, non-uniform scale, concave (trimesh) shapes, and recompiles when shared bodies change.
extends TestCase

# Model coordinates are Z-up: model y = 3 is Godot x = -3.
const BALLS := """
<mujoco>
  <worldbody>
    <body name="on_hfield" pos="0 0 1"><freejoint/><geom type="sphere" size="0.1"/></body>
    <body name="on_plane" pos="0 -3 1"><freejoint/><geom type="sphere" size="0.1"/></body>
    <body name="on_capsule" pos="0 3 1"><freejoint/><geom type="sphere" size="0.1"/></body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var tick := 0
var r := {}
var ok := true
var rec := 0
var crate: StaticBody3D

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _static(name: String, shape: Shape3D, xform: Transform3D) -> StaticBody3D:
	var b := StaticBody3D.new()
	b.name = name
	var cs := CollisionShape3D.new()
	cs.shape = shape
	b.add_child(cs)
	b.transform = xform
	add_child(b)
	return b

func _ready() -> void:
	# A height map under the first ball: a 5 x 5 grid, 0.2 m high in the middle.
	var hm := HeightMapShape3D.new()
	hm.map_width = 5
	hm.map_depth = 5
	var data := PackedFloat32Array()
	for z in 5:
		for x in 5:
			data.append(0.2 if x == 2 and z == 2 else 0.0)
	hm.map_data = data
	_static("Terrain", hm, Transform3D(Basis(), Vector3(0, 0, 0)))
	var wb := WorldBoundaryShape3D.new()
	_static("Ground", wb, Transform3D(Basis(), Vector3(3, -0.5, 0))) # plane at y = -0.5 under the second ball
	var cap := CapsuleShape3D.new()
	cap.radius = 0.1
	cap.height = 1.0
	_static("Log", cap, Transform3D(Basis(Vector3(0, 0, 1), PI / 2), Vector3(-3, 0, 0))) # lying along x
	var cyl := CylinderShape3D.new()
	_static("Post", cyl, Transform3D(Basis(), Vector3(6, 0, 0)))
	var sph := SphereShape3D.new()
	_static("Rock", sph, Transform3D(Basis(), Vector3(8, 0, 0)))
	crate = _static("Crate", BoxShape3D.new(), Transform3D(Basis().scaled(Vector3(2, 1, 1)), Vector3(10, 0, 0))) # non-uniform: as a mesh
	var concave := ConcavePolygonShape3D.new()
	concave.set_faces(PackedVector3Array([Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(0, 0, 1)]))
	_static("Concave", concave, Transform3D(Basis(), Vector3(12, 0, 0)))
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Balls"
	inst.model = MujocoModel.from_string(BALLS)
	add_child(inst)

func _physics_process(_d: float) -> void:
	tick += 1
	if tick == 120:
		var s := world.get_stats()
		# Terrain, Ground, Log, Post, Rock, Crate (as mesh), Concave (one triangle: one prism, D64).
		check("shared_geoms", int(s["shared_static_geoms"]) == 7, s["shared_static_geoms"])
		check("shared_bodies", int(s["shared_static_bodies"]) == 7, s["shared_static_bodies"])
		var on_h: float = inst.body("on_hfield").global_transform.origin.y
		check("rests_on_heightmap_peak", absf(on_h - 0.3) < 0.01, on_h)
		var on_p: float = inst.body("on_plane").global_transform.origin.y
		check("rests_on_world_boundary", absf(on_p - (-0.4)) < 0.01, on_p)
		var on_c: float = inst.body("on_capsule").global_transform.origin.y
		check("rests_on_capsule", absf(on_c - 0.2) < 0.01, on_c)
		var other = inst.body("on_capsule").get_contacts()[0]["other"] if inst.body("on_capsule").get_contacts().size() > 0 else null
		check("contact_other_is_node", other == get_node("Log"), str(other))
		rec = s["recompiles"]
		crate.position.x += 1.0 # moving a shared body recompiles (SPEC §6.4)
	if tick == 140: # background recompile: swapped in a few ticks later (SPEC §6.5)
		check("move_recompiles", int(world.get_stats()["recompiles"]) == rec + 1, int(world.get_stats()["recompiles"]) - rec)
		rec = world.get_stats()["recompiles"]
		_static("Added", BoxShape3D.new(), Transform3D(Basis(), Vector3(14, 0, 0)))
	if tick == 160:
		check("add_recompiles", int(world.get_stats()["recompiles"]) == rec + 1, int(world.get_stats()["recompiles"]) - rec)
		check("added_shared", int(world.get_stats()["shared_static_geoms"]) == 8, world.get_stats()["shared_static_geoms"])
		rec = world.get_stats()["recompiles"]
	if tick == 175:
		check("no_recompile_when_still", int(world.get_stats()["recompiles"]) == rec)
		finish(ok, r)
