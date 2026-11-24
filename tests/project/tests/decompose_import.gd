# SPEC §5.1.1 concave_collision: a box dropped into a U-shaped collision mesh rests on top of its
# convex hull with HULL (MuJoCo's own behaviour), and inside the U with DECOMPOSE (within V-HACD's
# bloat, ~2 cm here).
extends TestCase

var world: MujocoWorld
var hull: MujocoModel3D
var dec: MujocoModel3D
var tick := 0

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	hull = MujocoModel3D.new()
	hull.model = load("res://models/concave/u_hull.mjcf")
	add_child(hull)
	dec = MujocoModel3D.new()
	dec.model = load("res://models/concave/u_decompose.mjcf")
	dec.position = Vector3(3, 0, 0)
	add_child(dec)

func _physics_process(_d: float) -> void:
	tick += 1
	if tick < 150:
		return
	var log: String = dec.model.import_log
	var m := RegEx.create_from_string("decomposed into (\\d+) convex pieces").search(log)
	var pieces := int(m.get_string(1)) if m else 0
	var hull_y: float = hull.body("box").global_transform.origin.y
	var dec_y: float = dec.body("box").global_transform.origin.y
	var dec_x: float = dec.body("box").global_transform.origin.x - 3.0
	finish(pieces >= 3 and absf(hull_y - 1.1) < 0.01 and absf(dec_y - 0.3) < 0.04 and absf(dec_x) < 0.2, {
		"pieces": pieces, "hull_box_y": hull_y, "decomposed_box_y": dec_y, "decomposed_box_x": dec_x})
