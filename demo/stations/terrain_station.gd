# Trimesh terrain: a staircase and a bumpy valley built as one Godot triangle mesh
# (ConcavePolygonShape3D on a StaticBody3D, exactly what an imported level gives you). MuJoCo sees it
# exactly: the world turns it into convex prisms behind the faces, merging flat neighbours (D64).
# The MuJoCo humanoid ragdolls down it and is put back every few seconds.
extends Node3D

const RESPAWN_SECONDS := 7.0
const STEPS := 5
const STEP_RISE := 0.12
const STEP_RUN := 0.22
const WIDTH := 1.3

@export var humanoid_path: NodePath = ^"Humanoid"

var humanoid: MujocoModel3D
var t := 0.0
var lowest := INF ## lowest torso height reached since the last respawn (shown by the HUD)
var tumbles := 0

func _ready() -> void:
	humanoid = get_node(humanoid_path)
	_build_terrain()

func _physics_process(delta: float) -> void:
	t += delta
	if humanoid == null or humanoid.model == null:
		return
	var torso := humanoid.body("torso")
	if torso and torso.is_valid():
		lowest = minf(lowest, torso.global_transform.origin.y - global_position.y)
	if t >= RESPAWN_SECONDS:
		t = 0.0
		tumbles += 1
		lowest = INF
		humanoid.reset()
		if torso and torso.is_valid():
			torso.linear_velocity = global_transform.basis * Vector3(1.2, 0, 0)

func _build_terrain() -> void:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var z0 := -WIDTH * 0.5
	var z1 := WIDTH * 0.5
	var top := STEPS * STEP_RISE
	var x := -1.3
	# Landing at the top, then the steps, each a tread and a riser.
	_quad(st, Vector3(x, top, z0), Vector3(x, top, z1), Vector3(-0.9, top, z1), Vector3(-0.9, top, z0))
	_box_sides(st, x, -0.9, top, z0, z1)
	x = -0.9
	for i in STEPS:
		var h := top - (i + 1) * STEP_RISE
		_quad(st, Vector3(x, h + STEP_RISE, z0), Vector3(x, h + STEP_RISE, z1), Vector3(x, h, z1), Vector3(x, h, z0)) # riser, facing +x
		_quad(st, Vector3(x, h, z0), Vector3(x, h, z1), Vector3(x + STEP_RUN, h, z1), Vector3(x + STEP_RUN, h, z0)) # tread
		if h > 0.0:
			_box_sides(st, x, x + STEP_RUN, h, z0, z1)
		x += STEP_RUN
	# A bumpy valley after the stairs: a 12 x 8 grid of quads.
	var nx := 12
	var nz := 8
	var x_end := x + 1.4
	for i in nx:
		for k in nz:
			var xa := lerpf(x, x_end, float(i) / nx)
			var xb := lerpf(x, x_end, float(i + 1) / nx)
			var za := lerpf(z0, z1, float(k) / nz)
			var zb := lerpf(z0, z1, float(k + 1) / nz)
			_quad(st, Vector3(xa, _bump(xa, za, x, x_end), za), Vector3(xa, _bump(xa, zb, x, x_end), zb),
				Vector3(xb, _bump(xb, zb, x, x_end), zb), Vector3(xb, _bump(xb, za, x, x_end), za))
	st.generate_normals()
	var mesh := st.commit()
	var body := StaticBody3D.new()
	body.name = "Terrain"
	var cs := CollisionShape3D.new()
	cs.shape = mesh.create_trimesh_shape()
	body.add_child(cs)
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.55, 0.5, 0.42)
	mat.roughness = 0.9
	mi.material_override = mat
	body.add_child(mi)
	add_child(body)

func _bump(px: float, pz: float, xa: float, xb: float) -> float:
	var edge := clampf(minf(px - xa, xb - px) * 4.0, 0.0, 1.0) # flat where it meets the stairs and the floor
	return 0.002 + edge * (0.07 + 0.05 * sin(px * 9.0) * cos(pz * 7.0))

# A quad given counter-clockwise as seen from its front, as two triangles wound the way Godot expects
# (clockwise from the front).
func _quad(st: SurfaceTool, a: Vector3, b: Vector3, c: Vector3, d: Vector3) -> void:
	for p in [a, c, b, a, d, c]:
		st.add_vertex(p)

# The two side walls of a block from y = 0 to y = h between x0 and x1.
func _box_sides(st: SurfaceTool, x0: float, x1: float, h: float, z0: float, z1: float) -> void:
	_quad(st, Vector3(x0, 0, z0), Vector3(x0, h, z0), Vector3(x1, h, z0), Vector3(x1, 0, z0)) # facing -z
	_quad(st, Vector3(x1, 0, z1), Vector3(x1, h, z1), Vector3(x0, h, z1), Vector3(x0, 0, z1)) # facing +z
