# SPEC §13 M3: a free-floating MuJoCo box dropped onto shared, decomposed level geometry rests
# without penetrating more than its margin.
extends TestCase

const MARGIN := 0.001
const BOX := """
<mujoco>
  <worldbody>
    <body name="box" pos="0 0 0.6">
      <freejoint/>
      <geom name="box" type="box" size="0.05 0.05 0.05" margin="%f" mass="1"/>
    </body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var level: StaticBody3D
var pieces := 0
var tick := 0

# A concave L-shaped block (floor slab plus a wall), as a triangle soup.
func _l_block() -> ConcavePolygonShape3D:
	var poly := PackedVector2Array([Vector2(-1, -0.2), Vector2(1, -0.2), Vector2(1, 0.0), Vector2(-0.4, 0.0),
		Vector2(-0.4, 0.6), Vector2(-1, 0.6)]) # x, y
	var tris := Geometry2D.triangulate_polygon(poly)
	var faces := PackedVector3Array()
	for z in [-0.5, 0.5]:
		for i in range(0, tris.size(), 3):
			var idx := [tris[i], tris[i + 1], tris[i + 2]]
			if z < 0:
				idx.reverse()
			for k in idx:
				faces.append(Vector3(poly[k].x, poly[k].y, z))
	for i in poly.size():
		var a := poly[i]
		var b := poly[(i + 1) % poly.size()]
		faces.append_array([Vector3(a.x, a.y, -0.5), Vector3(b.x, b.y, -0.5), Vector3(b.x, b.y, 0.5)])
		faces.append_array([Vector3(a.x, a.y, -0.5), Vector3(b.x, b.y, 0.5), Vector3(a.x, a.y, 0.5)])
	var s := ConcavePolygonShape3D.new()
	s.set_faces(faces)
	return s

func _ready() -> void:
	level = StaticBody3D.new()
	level.name = "Level"
	var cs := CollisionShape3D.new()
	cs.shape = _l_block()
	level.add_child(cs)
	add_child(level)
	pieces = MujocoConvexDecomposition.decompose_tree(level)
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Drop"
	inst.model = MujocoModel.from_string(BOX % MARGIN)
	inst.position = Vector3(0.4, 0, 0) # over the low part of the L (floor top at y = 0)
	add_child(inst)

func _physics_process(_d: float) -> void:
	tick += 1
	if tick < 180:
		return
	var box := inst.body("box")
	var contacts := box.get_contacts()
	var penetration := 0.0
	var others := {}
	for c in contacts:
		penetration = maxf(penetration, c["depth"])
		others[str(c["other"].name) if c["other"] else "none"] = true
	var s := world.get_stats()
	var y: float = box.global_transform.origin.y
	var resting: bool = box.linear_velocity.length() < 1e-3
	finish(level.get_child_count() > 1 and int(s["shared_static_geoms"]) == level.get_child_count() and resting and penetration <= MARGIN and contacts.size() > 0 and others.has("Level"), {
		"convex_pieces": level.get_child_count(), "shared_geoms": s["shared_static_geoms"], "resting": resting,
		"speed": box.linear_velocity.length(), "penetration": penetration, "margin": MARGIN, "contacts": contacts.size(),
		"box_y": y, "surface_gap": y - 0.05, "contact_other": others.keys()})
