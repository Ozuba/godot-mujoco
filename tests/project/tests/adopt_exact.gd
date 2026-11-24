# SPEC §13 M5: an "exact" convex-mesh tool recompiles the world once on its first adoption and never
# again: not when adopted again, not for another tool with identical shapes.
extends TestCase

var world: MujocoWorld
var arm: MujocoModel3D
var shape: ConvexPolygonShape3D
var tools: Array[RigidBody3D] = []
var tick := 0
var phase := "start"
var phase_tick := 0
var r := {}
var ok := true
var rec0 := 0
var adoptions: Array[String] = []

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _tool(name: String) -> RigidBody3D:
	var t := RigidBody3D.new()
	t.name = name
	t.mass = 0.3
	t.set_meta("mujoco_adoption", "exact")
	var cs := CollisionShape3D.new()
	cs.shape = shape # shared resource: identical shapes
	t.add_child(cs)
	t.position = Vector3(5, 0.1, 0) # far from the arm
	add_child(t)
	tools.append(t)
	return t

func _drop_near_arm(t: RigidBody3D) -> void:
	t.global_position = Vector3(0.25, 0.3, 0.1)
	t.linear_velocity = Vector3.ZERO
	t.angular_velocity = Vector3.ZERO

func _send_away(t: RigidBody3D) -> void:
	world.release(t)
	t.global_position = Vector3(5, 0.1, 0)
	t.linear_velocity = Vector3.ZERO

func _ready() -> void:
	shape = ConvexPolygonShape3D.new() # a wedge-like convex tool
	shape.points = PackedVector3Array([Vector3(-0.1, 0, -0.03), Vector3(0.1, 0, -0.03), Vector3(-0.1, 0, 0.03), Vector3(0.1, 0, 0.03),
		Vector3(-0.1, 0.05, 0), Vector3(0.1, 0.05, 0)])
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	add_child(world)
	world.body_adopted.connect(func(b): adoptions.append(b.name))
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	arm.interaction_radius = 0.3 # the volume reaches the floor around the base
	add_child(arm)
	_tool("ToolA")
	_tool("ToolB")

func _compiled() -> bool:
	return not world.get_stats()["compiling"] and not world.get_stats().get("dirty", false)

func _physics_process(_d: float) -> void:
	tick += 1
	phase_tick += 1
	var s := world.get_stats()
	match phase:
		"start":
			if tick == 30 and _compiled():
				rec0 = s["recompiles"]
				_drop_near_arm(tools[0])
				phase = "first"
				phase_tick = 0
		"first":
			# First adoption: one recompile adds the exact slot, then the tool is adopted.
			if world.get_adopted_bodies().has(tools[0]) and phase_tick > 5:
				check("first_adoption_recompiles_once", int(s["recompiles"]) == rec0 + 1, int(s["recompiles"]) - rec0)
				r["first_adoption_after_ticks"] = phase_tick
				_send_away(tools[0])
				phase = "again"
				phase_tick = 0
			elif phase_tick > 3000:
				finish(false, {"error": "ToolA was never adopted", "stats": s})
		"again":
			if phase_tick == 20:
				_drop_near_arm(tools[0])
			if phase_tick > 20 and world.get_adopted_bodies().has(tools[0]):
				check("second_adoption_no_recompile", int(s["recompiles"]) == rec0 + 1, int(s["recompiles"]) - rec0)
				_send_away(tools[0])
				phase = "other"
				phase_tick = 0
			elif phase_tick > 600:
				finish(false, {"error": "ToolA wasn't adopted again", "stats": s})
		"other":
			if phase_tick == 20:
				_drop_near_arm(tools[1])
			if phase_tick > 20 and world.get_adopted_bodies().has(tools[1]):
				check("identical_shapes_reuse_slot", int(s["recompiles"]) == rec0 + 1, int(s["recompiles"]) - rec0)
				var h: Dictionary = world.get_last_handover()
				check("momentum_exact_slot", maxf(h["linear_rel_error"], h["angular_rel_error"]) < 1e-9, maxf(h["linear_rel_error"], h["angular_rel_error"]))
				r["adoptions"] = adoptions
				finish(ok, r)
			elif phase_tick > 600:
				finish(false, {"error": "ToolB wasn't adopted", "stats": s})
