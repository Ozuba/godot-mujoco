# Scene-level conveniences (DECISIONS.md D63):
#  - MujocoAttachment3D.body/site and MujocoModel3D.keyframe list the model's names in the inspector;
#  - a MujocoWeld3D in the scene holds a box 0.6 m from the Panda's hand, at a different orientation,
#    from startup while the arm swings (the hold point sits at the lighter body's center of mass);
#  - the weld keeps holding through a recompile (equality state is carried over);
#  - MujocoAttachment3D.contact_monitor forwards its body's contact_started/contact_ended;
#  - deactivating the weld lets the box fall.
# Headless ticks outrun background compiles (D57), so phases wait on the world's stats.
#   --threaded=0|1
extends TestCase

const BOX := """
<mujoco><worldbody>
  <body name="box" pos="0 0 0"><freejoint/><geom type="box" size="0.03 0.03 0.03" mass="0.1"/></body>
</worldbody></mujoco>
"""

var world: MujocoWorld
var panda: MujocoModel3D
var hand: MujocoAttachment3D
var held: MujocoModel3D
var dropped: MujocoModel3D
var weld: MujocoWeld3D
var tick := 0
var r := {}
var ok := true
var home: PackedFloat64Array
var rel0 := Transform3D()
var phase := "wait_weld"
var phase_tick := 0
var rec0 := 0
var started: Array = []
var ended: Array = []

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _hint(obj: Object, prop: String) -> Dictionary:
	for p in obj.get_property_list():
		if p["name"] == prop:
			return p
	return {}

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	panda = MujocoModel3D.new()
	panda.name = "Panda"
	panda.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	panda.keyframe = "home"
	add_child(panda)
	hand = MujocoAttachment3D.new()
	hand.name = "Hand"
	hand.body = "hand"
	panda.add_child(hand)
	var link6 := MujocoAttachment3D.new() # where the dropped box lands
	link6.body = "link6"
	link6.contact_monitor = true
	link6.contact_started.connect(func(o): started.append(o))
	link6.contact_ended.connect(func(o): ended.append(o))
	panda.add_child(link6)
	held = MujocoModel3D.new()
	held.name = "Held"
	held.model = MujocoModel.from_string(BOX)
	held.position = Vector3(0.6, 0.9, 0.3) # anywhere: the weld holds the pose it starts in
	held.rotation = Vector3(0.3, 0.5, 0.0)
	add_child(held)
	weld = MujocoWeld3D.new()
	weld.name = "Weld"
	add_child(weld)
	weld.node_a = weld.get_path_to(hand)
	weld.node_b = weld.get_path_to(held) # a MujocoModel3D: its root body
	var bh := _hint(hand, "body")
	var kh := _hint(panda, "keyframe")
	check("body_dropdown", bh.get("hint") == PROPERTY_HINT_ENUM_SUGGESTION and "hand" in str(bh.get("hint_string")).split(","), bh.get("hint_string", ""))
	check("keyframe_dropdown", kh.get("hint") == PROPERTY_HINT_ENUM_SUGGESTION and "home" in str(kh.get("hint_string")).split(","), kh.get("hint_string", ""))

func _rel() -> Transform3D:
	return panda.body("hand").global_transform.affine_inverse() * held.body("box").global_transform

func _go(p: String) -> void:
	phase = p
	phase_tick = tick

func _physics_process(_d: float) -> void:
	tick += 1
	var since := tick - phase_tick
	if tick == 2:
		home = panda.get_ctrl()
	if tick > 2000:
		check("timeout_in_" + phase, false)
		finish(false, r)
		return
	match phase:
		"wait_weld":
			if weld.get_equality() and weld.get_equality().is_valid() and weld.get_equality().active:
				rel0 = _rel()
				r["weld_active_tick"] = tick
				_go("swing")
		"swing":
			var u := home.duplicate()
			u[0] += 0.8 * minf(1.0, since / 60.0)
			panda.set_ctrl(u)
			if since == 90:
				check("weld_holds_while_swinging", _rel().origin.distance_to(rel0.origin) < 0.01 and absf(panda.get_qpos()[0] - home[0]) > 0.5, _rel().origin.distance_to(rel0.origin))
				# Drop a box onto the arm (adding a model recompiles the world in the background).
				rec0 = int(world.get_stats()["recompiles"])
				dropped = MujocoModel3D.new()
				dropped.model = MujocoModel.from_string(BOX)
				dropped.position = panda.body("hand").global_transform.origin + Vector3(0, 0.25, 0)
				add_child(dropped)
				_go("wait_recompile")
		"wait_recompile":
			if int(world.get_stats()["recompiles"]) > rec0 and not world.get_stats()["compiling"]:
				_go("drop")
		"drop":
			if since == 60:
				check("weld_survives_recompile", weld.get_equality().active and _rel().origin.distance_to(rel0.origin) < 0.01, _rel().origin.distance_to(rel0.origin))
				check("attachment_contact_started", started.size() > 0, started.map(func(o): return str(o)))
				dropped.body("box").global_transform = Transform3D(Basis(), Vector3(3, 0.5, 0)) # away from the arm
				weld.active = false
				_go("released")
		"released":
			if since == 100:
				check("attachment_contact_ended", ended.size() > 0, ended.size())
				check("weld_releases", held.body("box").global_transform.origin.y < 0.2, held.body("box").global_transform.origin.y)
				finish(ok, r)
