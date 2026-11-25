# Interaction demo: MuJoCo robots and Godot physics in one scene. The stations are nodes in
# interaction.tscn (move or edit them in the editor); this script drives them.
#  - Pick and place: the Panda grasps Godot rigid boxes (adopted by MuJoCo while it holds them) and
#    drops them into a Godot bin, where Godot physics takes them back.
#  - Ball rain: Godot balls hit a standing Go2. They bounce off its proxies; the Go2 feels them
#    through their mirrors and recovers under its PD controller.
#  - Turnstile: a Godot AnimatableBody3D sweeps MuJoCo crates around a Godot pen.
#  - Click to throw your own balls at anything.
# Controls: left click throw, Ctrl + left drag grabs anything (MujocoPerturber node), right drag orbit, wheel zoom, 1/2/3/0 focus, F1 debug draw, P pause.
# `-- --smoke=<out.json>` runs headless for a while and checks that everything interacted.
# `-- --shot=<file.png>@<tick>[,...]` saves screenshots (windowed runs), `--view=<0-3>` picks the
# camera, `--debug` starts with debug draw.
extends Node3D

const DEBUG_FLAGS := 2 | 4 | 8 | 128 # collision geoms, contacts, contact forces, adopted bodies

@onready var world: MujocoWorld = $MujocoWorld
@onready var cam: Camera3D = $Camera3D
@onready var hud: Label = $HUD
@onready var panda: MujocoModel3D = $PickAndPlace/Panda
@onready var bin: Node3D = $PickAndPlace/Bin
@onready var go2: MujocoModel3D = $BallRain/Go2
@onready var crates: MujocoModel3D = $TurnstilePen/Crates
@onready var turnstile: AnimatableBody3D = $TurnstilePen/Turnstile

var panda_home: PackedFloat64Array
var go2_home: PackedFloat64Array

# Pick and place state.
var phase := "start"
var phase_tick := 0
var grasp_center := Vector3()
var box: RigidBody3D
var cycles := 0
var boxes: Array[RigidBody3D] = []
var balls: Array[RigidBody3D] = []

# Camera orbit.
var focus := Vector3(-0.2, 0.3, 0)
var yaw := 0.0
var pitch := -0.55
var dist := 5.8
var orbiting := false

var tick := 0
var smoke_out := ""
var stats := {"adoptions": 0, "releases": 0, "go2_max_push": 0.0, "crates_moved": 0.0, }
var crate_start: Array[Vector3] = []
var shots := {} # tick -> png path

func _ready() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--smoke="):
			smoke_out = a.trim_prefix("--smoke=")
		elif a.begins_with("--shot="):
			for item in a.trim_prefix("--shot=").split(","):
				shots[int(item.get_slice("@", 1))] = item.get_slice("@", 0)
		elif a.begins_with("--view="):
			_view(int(a.trim_prefix("--view=")))
		elif a == "--debug":
			world.debug_draw = DEBUG_FLAGS
	if smoke_out != "":
		seed(7) # repeatable ball rain for the check
	world.body_adopted.connect(func(_b): stats["adoptions"] += 1)
	world.body_released.connect(func(_b): stats["releases"] += 1)
	panda_home = panda.get_ctrl()
	go2_home = go2.get_qpos()
	_update_camera()

func _mat(c: Color, rough := 0.8) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = c
	m.roughness = rough
	return m

# ---------------------------------------------------------------------------------------------
# Spawned Godot bodies

func _spawn_box(pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	b.mass = 0.05
	var cs := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.03, 0.03, 0.03)
	cs.shape = shape
	b.add_child(cs)
	var mi := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = shape.size
	mi.mesh = mesh
	mi.material_override = _mat(Color.from_hsv(randf(), 0.7, 0.95))
	b.add_child(mi)
	b.physics_material_override = PhysicsMaterial.new()
	b.physics_material_override.friction = 1.5
	b.position = pos
	add_child(b)
	boxes.append(b)
	if boxes.size() > 14:
		boxes.pop_front().queue_free()
	return b

func _spawn_ball(pos: Vector3, vel: Vector3, color: Color, radius := 0.07, mass := 0.3) -> RigidBody3D:
	var b := RigidBody3D.new()
	b.mass = mass
	var cs := CollisionShape3D.new()
	var shape := SphereShape3D.new()
	shape.radius = radius
	cs.shape = shape
	b.add_child(cs)
	var mi := MeshInstance3D.new()
	var mesh := SphereMesh.new()
	mesh.radius = radius
	mesh.height = radius * 2
	mi.mesh = mesh
	mi.material_override = _mat(color, 0.3)
	b.add_child(mi)
	b.physics_material_override = PhysicsMaterial.new()
	b.physics_material_override.bounce = 0.4
	b.continuous_cd = true # thrown at 9 m/s: 15 cm per tick, close to the floor's thickness
	b.position = pos
	b.linear_velocity = vel
	add_child(b)
	balls.append(b)
	if balls.size() > 36:
		balls.pop_front().queue_free()
	return b

# ---------------------------------------------------------------------------------------------
# Behaviour

func _physics_process(_delta: float) -> void:
	tick += 1
	_pick_and_place()
	_go2_stance()
	turnstile.rotation.y += 0.9 / Engine.physics_ticks_per_second
	if tick % 75 == 0:
		# A ball lobbed at the Go2 from a random side.
		var a := randf() * TAU
		var from := go2_pos() + Vector3(cos(a) * 1.6, 1.0, sin(a) * 1.6)
		var to := go2_pos() + Vector3(0, 0.3, 0)
		var dir := (to - from)
		_spawn_ball(from, dir.normalized() * 3.2 + Vector3(0, 1.2, 0), Color(0.95, 0.75, 0.1), 0.06, 0.12)
	if tick == 2:
		for k in 15:
			crate_start.append(crates.body("crate%d" % k).global_transform.origin)
	if tick % 10 == 0:
		_update_stats()
	if tick % 300 == 0:
		var st := world.get_stats()
		print("S %d tick %.0f step %.0f sync %.0f substeps %d contacts %d mirrors %d proxies %d adopted %d iters %s" % [tick, st["tick_time_usec"], st["step_time_usec"], st["sync_time_usec"], st["substeps"], st["contacts"], st["mirrors"], st["proxies"], st["adopted"], st["solver_iterations"]])
	if shots.has(tick):
		get_viewport().get_texture().get_image().save_png(shots[tick])
		shots.erase(tick)
		if shots.is_empty() and smoke_out == "":
			get_tree().quit()
	if smoke_out != "" and tick == 2400:
		_write_smoke()

func pen_center() -> Vector3:
	return $TurnstilePen.global_position

func go2_pos() -> Vector3:
	return $BallRain.global_position

func _set_panda(changes: Dictionary) -> void:
	var u := panda_home.duplicate()
	for k in changes:
		u[k] = changes[k]
	panda.set_ctrl(u)

# The cycle from tests/adopt_grasp.gd, looped: a box appears on a pedestal between the open
# fingers (and is adopted), the gripper closes, the arm lifts and swings, and opens over the bin.
func _pick_and_place() -> void:
	phase_tick += 1
	match phase:
		"start":
			if tick == 20:
				# Between the open fingertips in the home pose, just above the pedestal.
				var lf: Transform3D = panda.body("left_finger").global_transform
				var rf: Transform3D = panda.body("right_finger").global_transform
				var approach: Vector3 = panda.body("hand").global_transform.basis.z.normalized()
				grasp_center = (lf.origin + rf.origin) * 0.5 + approach * 0.045
				_next("spawn")
		"spawn":
			_set_panda({7: 255.0})
			if phase_tick == 40:
				box = _spawn_box(grasp_center)
				_next("settle")
		"settle":
			if phase_tick == 30:
				_next("close")
		"close":
			_set_panda({7: 0.0})
			if phase_tick == 60:
				_next("lift")
		"lift":
			_set_panda({7: 0.0, 1: panda_home[1] - 0.45 * minf(1.0, phase_tick / 60.0)})
			if phase_tick == 90:
				_next("swing")
		"swing":
			_set_panda({7: 0.0, 1: panda_home[1] - 0.45, 0: panda_home[0] + 1.2 * minf(1.0, phase_tick / 60.0)})
			# Hold until the arm is still, so the box drops straight down.
			if phase_tick >= 120 and panda.body("hand").linear_velocity.length() < 0.01:
				_next("drop")
		"drop":
			_set_panda({7: 255.0, 1: panda_home[1] - 0.45, 0: panda_home[0] + 1.2})
			if phase_tick == 50:
				_next("return")
		"return":
			var k := minf(1.0, phase_tick / 90.0)
			_set_panda({7: 255.0, 1: panda_home[1] - 0.45 * (1.0 - k), 0: panda_home[0] + 1.2 * (1.0 - k)})
			if phase_tick == 150:
				cycles += 1
				_next("spawn")

func _next(p: String) -> void:
	phase = p
	phase_tick = 0

func _go2_stance() -> void:
	var q := go2.get_qpos()
	var v := go2.get_qvel()
	var g := PackedFloat64Array()
	g.resize(12)
	for i in 12:
		g[i] = clampf(60.0 * (go2_home[7 + i] - q[7 + i]) - 2.0 * v[6 + i], -23.7, 23.7)
	go2.set_ctrl(g)

func _update_stats() -> void:
	var base: Vector3 = go2.body("base").global_transform.origin
	stats["go2_max_push"] = maxf(stats["go2_max_push"], Vector2(base.x - go2_pos().x, base.z - go2_pos().z).length())
	if crate_start.size() == 15:
		var moved := 0.0
		for k in 15:
			moved += crates.body("crate%d" % k).global_transform.origin.distance_to(crate_start[k])
		stats["crates_moved"] = moved / 15.0
	var s := world.get_stats()
	hud.text = "MuJoCo + Godot interaction   [LMB throw  Ctrl+drag grab  RMB orbit  wheel zoom  1/2/3/0 focus  F1 debug draw  P pause]\n" + \
		"tick %.0f us (MuJoCo step %.0f us)   mirrors %d   proxies %d   adopted %d   recompiles %d\n" % [
			s.get("tick_time_usec", 0), s.get("step_time_usec", 0), s.get("mirrors", 0), s.get("proxies", 0),
			world.get_adopted_bodies().size(), s.get("recompiles", 0)] + \
		"pick & place cycles %d (adoptions %d, releases %d)   Go2 pushed up to %.2f m   crates swept %.2f m on average" % [
			cycles, stats["adoptions"], stats["releases"], stats["go2_max_push"], stats["crates_moved"]]

# ---------------------------------------------------------------------------------------------
# Input and camera

func _unhandled_input(e: InputEvent) -> void:
	if e is InputEventMouseButton:
		if e.button_index == MOUSE_BUTTON_LEFT and e.pressed and not e.ctrl_pressed: # Ctrl + drag: the Perturber
			var o := cam.project_ray_origin(e.position)
			var d := cam.project_ray_normal(e.position)
			_spawn_ball(o + d * 0.5, d * 9.0, Color.from_hsv(randf(), 0.8, 1.0), 0.09)
		elif e.button_index == MOUSE_BUTTON_RIGHT:
			orbiting = e.pressed
		elif e.button_index == MOUSE_BUTTON_WHEEL_UP and e.pressed:
			dist = maxf(1.5, dist * 0.9)
			_update_camera()
		elif e.button_index == MOUSE_BUTTON_WHEEL_DOWN and e.pressed:
			dist = minf(20.0, dist * 1.1)
			_update_camera()
	elif e is InputEventMouseMotion and orbiting:
		yaw -= e.relative.x * 0.005
		pitch = clampf(pitch - e.relative.y * 0.005, -1.4, -0.05)
		_update_camera()
	elif e is InputEventKey and e.pressed and not e.echo:
		match e.keycode:
			KEY_0, KEY_1, KEY_2, KEY_3:
				_view(e.keycode - KEY_0)
			KEY_F1:
				world.debug_draw = 0 if world.debug_draw != 0 else DEBUG_FLAGS
			KEY_P:
				world.paused = not world.paused

func _view(n: int) -> void:
	match n:
		1:
			_focus(pen_center(), 3.8, 0.0, -0.75)
		2:
			_focus(Vector3(-0.15, 0.35, -0.3), 2.4, -0.7, -0.4)
		3:
			_focus(go2_pos() + Vector3(0, 0.2, 0), 2.6, 0.5, -0.4)
		_:
			_focus(Vector3(-0.2, 0.3, 0), 5.8, 0.0, -0.55)

func _focus(p: Vector3, d: float, y: float, pt: float) -> void:
	focus = p
	dist = d
	yaw = y
	pitch = pt
	_update_camera()

func _update_camera() -> void:
	var offset := Basis(Vector3.UP, yaw) * Basis(Vector3.RIGHT, pitch) * Vector3(0, 0, dist)
	cam.position = focus + offset
	cam.look_at(focus)

# ---------------------------------------------------------------------------------------------
# Smoke check (headless): every kind of interaction happened.

func _write_smoke() -> void:
	var in_bin := 0
	for b in boxes:
		if is_instance_valid(b) and bin and not b.freeze:
			var local := bin.global_transform.affine_inverse() * b.global_position
			if absf(local.x) < 0.19 and absf(local.z) < 0.19 and local.y < 0.1:
				in_bin += 1
	var base_y: float = go2.body("base").global_transform.origin.y
	var r := {"cycles": cycles, "adoptions": stats["adoptions"], "releases": stats["releases"], "boxes_in_bin": in_bin,
		"go2_max_push": stats["go2_max_push"], "go2_standing": base_y > 0.2, "go2_base_y": base_y,
		"crates_moved": stats["crates_moved"], "mirrors": world.get_stats()["mirrors"], "recompiles": world.get_stats()["recompiles"]}
	var ok: bool = cycles >= 3 and in_bin >= 2 and stats["releases"] >= 2 and stats["go2_max_push"] > 0.005 and r["go2_standing"] and stats["crates_moved"] > 0.1
	r["passed"] = ok
	var f := FileAccess.open(smoke_out, FileAccess.WRITE)
	f.store_line(JSON.stringify(r))
	f.close()
	print("RESULT " + JSON.stringify(r))
	get_tree().quit(0 if ok else 1)
