# Demo: the Panda waves, the Go2 holds its stance with a PD controller, the Collada arm swings.
# `-- --smoke=<out.json>` runs 180 ticks, writes a summary and quits (used by the export test).
extends Node3D

@onready var world: MujocoWorld = $MujocoWorld
@onready var panda: MujocoModel3D = $Panda
@onready var go2: MujocoModel3D = $Go2
@onready var arm: MujocoModel3D = $ColladaArm

var smoke_out := ""
var tick := 0
var panda_home: PackedFloat64Array
var go2_home: PackedFloat64Array

func _ready() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--smoke="):
			smoke_out = a.trim_prefix("--smoke=")
	for inst in [panda, go2, arm]:
		if inst.model == null:
			push_error("demo: model of %s did not load; run the editor import first" % inst.name)
			if smoke_out != "":
				get_tree().quit(2)
			set_physics_process(false)
			return
	panda_home = panda.get_ctrl()
	go2_home = go2.get_qpos()
	_spawn_godot_props()

# Godot physics next to MuJoCo (SPEC M3): a Godot floor (shared into MuJoCo) and balls rolled at the
# robots; they bounce off the robots' proxies.
func _spawn_godot_props() -> void:
	var floor_body := StaticBody3D.new()
	floor_body.name = "GodotFloor"
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.95, 0.75, 0.1)
	for i in 3:
		var ball := RigidBody3D.new()
		ball.name = "Ball%d" % i
		ball.mass = 0.3
		var cs := CollisionShape3D.new()
		var sphere := SphereShape3D.new()
		sphere.radius = 0.06
		cs.shape = sphere
		ball.add_child(cs)
		var mi := MeshInstance3D.new()
		var mesh := SphereMesh.new()
		mesh.radius = 0.06
		mesh.height = 0.12
		mi.mesh = mesh
		mi.material_override = mat
		ball.add_child(mi)
		ball.position = Vector3(-1.2 + 1.2 * i - 0.2, 0.06, 1.5)
		ball.linear_velocity = Vector3(0, 0, -2.5)
		add_child(ball)

func _physics_process(_delta: float) -> void:
	tick += 1
	var t := tick / 60.0
	var u := panda_home.duplicate()
	u[0] += 0.6 * sin(TAU * 0.25 * t)
	u[3] += 0.3 * sin(TAU * 0.5 * t)
	u[7] = 127.5 + 127.5 * sin(TAU * 0.5 * t)
	panda.set_ctrl(u)
	var q := go2.get_qpos()
	var v := go2.get_qvel()
	var g := PackedFloat64Array()
	g.resize(12)
	for i in 12:
		g[i] = clampf(60.0 * (go2_home[7 + i] - q[7 + i]) - 2.0 * v[6 + i], -23.7, 23.7)
	go2.set_ctrl(g)
	if smoke_out != "" and tick == 180:
		_write_smoke()

func _visuals(inst: Node) -> int:
	var n := 0
	for c in inst.get_children(true):
		if c.name == "_MujocoVisuals":
			n += c.get_child_count()
	return n

func _write_smoke() -> void:
	var r := {}
	var ok := true
	for inst in [panda, go2, arm]:
		var q: PackedFloat64Array = inst.get_qpos()
		var finite := true
		for x in q:
			finite = finite and not (is_nan(x) or is_inf(x))
		r[inst.name] = {"nq": q.size(), "visuals": _visuals(inst), "finite": finite}
		ok = ok and finite and q.size() > 0 and _visuals(inst) > 0
	r["go2_base_height"] = go2.body("base").global_transform.origin.y
	r["hand_marker_error"] = $Panda/HandMarker.global_transform.origin.distance_to(
		panda.body("hand").global_transform * Vector3(0, 0, 0.11))
	ok = ok and r["go2_base_height"] > 0.15 and r["hand_marker_error"] < 1e-4
	r["sim_time"] = world.get_sim_time()
	r["source_files_present"] = FileAccess.file_exists("res://models/collada_arm/collada_arm.urdf") or FileAccess.file_exists("res://models/menagerie/unitree_go2/go2.xml")
	r["passed"] = ok
	var f := FileAccess.open(smoke_out, FileAccess.WRITE)
	f.store_line(JSON.stringify(r))
	f.close()
	print("RESULT " + JSON.stringify(r))
	get_tree().quit(0 if ok else 1)
