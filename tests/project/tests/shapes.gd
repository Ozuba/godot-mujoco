# Godot shapes MuJoCo couldn't represent exactly before (DECISIONS.md D64):
#  - static trimeshes (ConcavePolygonShape3D): a subdivided floor (1800 triangles) and a box step become
#    a few convex prisms; MuJoCo boxes rest on them at the right height;
#  - bodies spawned at runtime (mirror pool): an AnimatableBody3D wedge (convex) and a trimesh platform
#    first get a bounding box / nothing, then a background recompile gives them their exact shapes;
#  - coupling: a RigidBody3D wedge touched by a MuJoCo sphere gets a coupling spare with its real shape
#    (after one recompile) instead of a fitted primitive.
# A MuJoCo sphere dropped on a wedge's thin end ends low (it rolls down the slope) only if the wedge is
# exact; on a bounding box or fitted box it would stay high.
#   --threaded=0|1
extends TestCase

const DROPS := """
<mujoco><worldbody>
  <body name="floor_box" pos="0 0 0"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.2"/></body>
  <body name="step_box" pos="0 0 0"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.2"/></body>
  <body name="platform_box" pos="0 0 0"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.2"/></body>
  <body name="mirror_ball" pos="0 0 0"><freejoint/><geom type="sphere" size="0.05" mass="0.1"/></body>
  <body name="couple_ball" pos="0 0 0"><freejoint/><geom type="sphere" size="0.05" mass="0.1"/></body>
</worldbody></mujoco>
"""
# Wedge: 0.4 x 0.4 base, 0.3 high at -x, a sharp edge at +x.
const WEDGE := [Vector3(-0.2, 0, -0.2), Vector3(0.2, 0, -0.2), Vector3(-0.2, 0, 0.2), Vector3(0.2, 0, 0.2),
	Vector3(-0.2, 0.3, -0.2), Vector3(-0.2, 0.3, 0.2)]

var world: MujocoWorld
var drops: MujocoModel3D
var tick := 0
var phase := "start"
var phase_tick := 0
var rec0 := 0
var r := {}
var ok := true
var couple_wedge: RigidBody3D

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _static(shape: Shape3D, pos: Vector3) -> void:
	var b := StaticBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = shape
	b.add_child(cs)
	b.position = pos
	add_child(b)

func _wedge_shape() -> ConvexPolygonShape3D:
	var s := ConvexPolygonShape3D.new()
	s.points = PackedVector3Array(WEDGE)
	return s

func _ready() -> void:
	var plane := PlaneMesh.new()
	plane.size = Vector2(12, 12)
	plane.subdivide_width = 29
	plane.subdivide_depth = 29
	_static(plane.create_trimesh_shape(), Vector3.ZERO) # a flat floor of 1800 triangles
	var step := BoxMesh.new()
	step.size = Vector3(0.6, 0.2, 0.6)
	_static(step.create_trimesh_shape(), Vector3(-2, 0.1, 0)) # a closed box as a trimesh
	world = MujocoWorld.new()
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	drops = MujocoModel3D.new()
	drops.model = MujocoModel.from_string(DROPS)
	add_child(drops)
	couple_wedge = RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = _wedge_shape()
	couple_wedge.add_child(cs)
	couple_wedge.mass = 2.0
	couple_wedge.position = Vector3(2, 0.0, 0)
	add_child(couple_wedge)

func _place(body: String, pos: Vector3) -> void:
	drops.body(body).global_transform = Transform3D(Basis(), pos)
	drops.body(body).linear_velocity = Vector3.ZERO
	drops.body(body).angular_velocity = Vector3.ZERO

func _y(body: String) -> float:
	return drops.body(body).global_transform.origin.y

func _go(p: String) -> void:
	phase = p
	phase_tick = tick

func _physics_process(_d: float) -> void:
	tick += 1
	var since := tick - phase_tick
	if tick > 3000:
		check("timeout_in_" + phase, false)
		finish(false, r)
		return
	match phase:
		"start":
			if since == 2:
				r["static_pieces"] = world.get_stats()["shared_static_geoms"]
				check("trimesh_merged", int(r["static_pieces"]) <= 20, r["static_pieces"]) # 1812 triangles; measured 7 + 6
				_place("floor_box", Vector3(0.5, 0.4, 1.0))
				_place("step_box", Vector3(-2, 0.5, 0))
				_place("couple_ball", Vector3(2.15, 0.6, 0)) # above the wedge's thin end
				_place("platform_box", Vector3(0, -5, 4)) # out of the way until the platform exists
				_place("mirror_ball", Vector3(0, -5, -4))
				# Spawned after the world compiled: mirror pool spares first.
				var wedge := AnimatableBody3D.new()
				var wcs := CollisionShape3D.new()
				wcs.shape = _wedge_shape()
				wedge.add_child(wcs)
				wedge.position = Vector3(0, 0, -2)
				add_child(wedge)
				var platform := AnimatableBody3D.new()
				var pcs := CollisionShape3D.new()
				var pm := BoxMesh.new()
				pm.size = Vector3(0.6, 0.1, 0.6)
				pcs.shape = pm.create_trimesh_shape()
				platform.add_child(pcs)
				platform.position = Vector3(0, 0.6, 2)
				add_child(platform)
				rec0 = int(world.get_stats()["recompiles"])
				_go("wait_recompile")
		"wait_recompile":
			# The mirrors' exact shapes and the coupled wedge's exact spare come with background recompiles.
			if int(world.get_stats()["recompiles"]) > rec0 and not world.get_stats()["compiling"] and since > 30:
				_place("mirror_ball", Vector3(0.15, 0.6, -2)) # above the mirrored wedge's thin end
				_place("platform_box", Vector3(0, 1.0, 2))
				_place("couple_ball", Vector3(2.15, 0.6, 0)) # again, now with the exact spare
				_go("settle")
		"settle":
			if since == 150:
				check("box_on_trimesh_floor", absf(_y("floor_box") - 0.05) < 0.003, _y("floor_box"))
				check("box_on_trimesh_step", absf(_y("step_box") - 0.25) < 0.003, _y("step_box"))
				check("box_on_trimesh_platform", absf(_y("platform_box") - 0.70) < 0.003, _y("platform_box"))
				check("ball_rolls_off_mirrored_wedge", _y("mirror_ball") < 0.12, _y("mirror_ball"))
				check("ball_rolls_off_coupled_wedge", _y("couple_ball") < 0.12, _y("couple_ball"))
				r["recompiles"] = int(world.get_stats()["recompiles"]) - rec0
				r["couplings"] = world.get_stats()["couplings"]
				finish(ok, r)
