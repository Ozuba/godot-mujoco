# godot-mujoco showcase: MuJoCo robots and Godot physics in one scene. The stations are nodes in
# interaction.tscn (move or edit them in the editor); this script drives the first three and the
# camera, the others have their own scripts in stations/.
#  1 Turnstile: a Godot AnimatableBody3D sweeps MuJoCo crates around a Godot pen (mirrors).
#  2 Pick and place: the Panda grasps Godot rigid boxes (adopted by MuJoCo while it holds them) and
#    drops them into a Godot bin, where Godot physics takes them back (adoption).
#  3 Ball rain: Godot balls hit a standing Go2; both react with their real masses (reaction coupling).
#  4 Trimesh terrain: the MuJoCo humanoid ragdolls down a Godot triangle-mesh staircase.
#  5 Weld & IK: a Panda reaches a crate with Jacobian IK; a contact signal turns on a MujocoWeld3D.
#  6 Controller: a cart-pole balanced by a MujocoController at 500 Hz.
#  7 Deformables: a cloth hammock catches MuJoCo balls; a soft cube drops on a height-field mound.
#  8 Tendons & mocap: a mocap crane hook carries a load on a rope tendon and a cable; an Atwood
#    machine runs a tendon over a wheel.
#  Click to throw balls at anything; hover anything to see what Godot's physics queries and
#  MuJoCo's exact ray (MujocoWorld.cast_ray) see there.
# Controls: left click throw, Ctrl + left drag grabs anything (MujocoPerturber node), right drag orbit, wheel zoom, 1-8/0 focus, F1 debug draw, P pause.
# `-- --smoke=<out.json>` runs headless for a while and checks that everything interacted.
# `-- --shot=<file.png>@<tick>[,...]` saves screenshots (windowed runs), `--view=<0-3>` picks the
# camera, `--debug` starts with debug draw, `--no-hud` hides the text overlays.
extends Node3D

const DEBUG_FLAGS := 2 | 4 | 8 | 32 | 128 # collision geoms, contacts, contact forces, joint axes and limits, adopted bodies

@onready var world: MujocoWorld = $MujocoWorld
@onready var cam: Camera3D = $Camera3D
@onready var hud: Label = $HUD
@onready var panda: MujocoModel3D = $PickAndPlace/Panda
@onready var bin: Node3D = $PickAndPlace/Bin
@onready var go2: MujocoModel3D = $BallRain/Go2
@onready var crates: MujocoModel3D = $TurnstilePen/Crates
@onready var turnstile: AnimatableBody3D = $TurnstilePen/Turnstile
@onready var terrain: Node3D = $TrimeshTerrain
@onready var weld_station: Node3D = $WeldStation
@onready var controller_station: Node3D = $ControllerStation
@onready var deformables_station: Node3D = $DeformablesStation
@onready var tendon_station: Node3D = $TendonStation

const STATIONS := [
	["Overview", "Every station at once. Hover anything: the line at the bottom is what a Godot raycast reports there."],
	["1  Turnstile (mirrors)", "A Godot AnimatableBody3D sweeps 15 MuJoCo crates. MuJoCo sees it as a mirror: a kinematic body it can't push back."],
	["2  Pick and place (adoption)", "The Panda grasps Godot RigidBody3D boxes. Inside its interaction_radius MuJoCo simulates them (green in debug draw) for real friction; in the bin Godot takes them back."],
	["3  Ball rain (reaction coupling)", "Godot balls hit the Go2. Each engine resolves the contact with both masses: the dog feels the hits and recovers under its PD controller."],
	["4  Trimesh terrain", "A Godot triangle mesh (stairs and bumps, ConcavePolygonShape3D) is exact in MuJoCo: convex prisms behind its faces. The humanoid ragdolls down it."],
	["5  Weld & IK", "Jacobian IK (MujocoBody.get_jacobian) brings the fingertips to the crate; the Fingertip attachment's contact_started signal turns on a MujocoWeld3D."],
	["6  Controller", "A MujocoController runs LQR between MuJoCo substeps (500 Hz) and keeps the cart-pole up. It gets shoved every 4 s; Ctrl + drag it yourself."],
	["7  Deformables (flex)", "A cloth (2D flex) catches MuJoCo balls; a soft cube (3D flex) drops on a height-field mound. Both are drawn from MuJoCo's vertices every tick, and Godot sees them: throw balls at the cloth and the mound."],
	["8  Tendons & mocap", "The hook is a mocap body moved from a script (MujocoBody.global_transform); the load hangs on a rope tendon, slack until taut, beside a cable. The Atwood machine's tendon wraps the wheel; MujocoTendon reports its length and force."],
]
var view := 0
var guide: Label
var signs: Array[Label3D] = []
var hide_hud := false
var hover_text := ""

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
var focus := Vector3(0, 0.3, -3.0)
var yaw := 0.0
var pitch := -0.62
var dist := 11.0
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
		elif a == "--no-hud":
			hide_hud = true # clean screenshots
	if smoke_out != "":
		seed(7) # repeatable ball rain for the check
	world.body_adopted.connect(func(_b): stats["adoptions"] += 1)
	world.body_released.connect(func(_b): stats["releases"] += 1)
	panda_home = panda.get_ctrl()
	go2_home = go2.get_qpos()
	guide = Label.new()
	guide.add_theme_color_override("font_color", Color(1, 1, 1))
	guide.add_theme_color_override("font_outline_color", Color(0, 0, 0))
	guide.add_theme_constant_override("outline_size", 4)
	guide.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	guide.set_anchors_preset(Control.PRESET_BOTTOM_WIDE)
	guide.offset_left = 12
	guide.offset_right = -12
	guide.offset_top = -96
	guide.offset_bottom = -8
	guide.vertical_alignment = VERTICAL_ALIGNMENT_BOTTOM
	add_child(guide)
	# Floating signs over the stations, shown in the overview.
	var anchors := [$TurnstilePen, $PickAndPlace/Panda, $BallRain, terrain, weld_station, controller_station, deformables_station, tendon_station]
	for i in anchors.size():
		var sign := Label3D.new()
		sign.text = ["1  Turnstile", "2  Pick & place", "3  Ball rain", "4  Trimesh terrain", "5  Weld & IK", "6  Controller", "7  Deformables", "8  Tendons & mocap"][i]
		sign.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		sign.pixel_size = 0.004
		sign.font_size = 56
		sign.outline_size = 14
		sign.no_depth_test = true
		sign.position = anchors[i].global_position + Vector3(0, 1.35, 0)
		add_child(sign)
		signs.append(sign)
		sign.visible = view == 0 # --view may have picked a station already
	if hide_hud:
		hud.visible = false
		guide.visible = false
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
				_next("spawn")
		"spawn":
			_set_panda({7: 255.0})
			# Wait until the hand is still (after startup or the return swing), so the box appears
			# between the open fingertips and stays there.
			if phase_tick >= 40 and panda.body("hand").linear_velocity.length() < 0.002 and panda.body("hand").angular_velocity.length() < 0.01:
				var lf: Transform3D = panda.body("left_finger").global_transform
				var rf: Transform3D = panda.body("right_finger").global_transform
				var approach: Vector3 = panda.body("hand").global_transform.basis.z.normalized()
				grasp_center = (lf.origin + rf.origin) * 0.5 + approach * 0.045
				# A box left behind by a missed grasp would overlap the new one: clear it.
				for b in boxes:
					if is_instance_valid(b) and b.global_position.distance_to(grasp_center) < 0.08:
						b.queue_free()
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
	var cp_angle: float = controller_station.angle()
	var bal = controller_station.balancer
	hud.text = "godot-mujoco showcase   [LMB throw  Ctrl+drag grab  RMB orbit  wheel zoom  1-8 / 0 stations  F1 debug draw  P pause]\n" + \
		"tick %.0f us (MuJoCo step %.0f us)   mirrors %d   proxies %d   adopted %d   recompiles %d\n" % [
			s.get("tick_time_usec", 0), s.get("step_time_usec", 0), s.get("mirrors", 0), s.get("proxies", 0),
			world.get_adopted_bodies().size(), s.get("recompiles", 0)] + \
		"pick & place cycles %d (adoptions %d, releases %d)   Go2 pushed up to %.2f m   crates swept %.2f m on average\n" % [
			cycles, stats["adoptions"], stats["releases"], stats["go2_max_push"], stats["crates_moved"]] + \
		"humanoid tumbles %d   welds %d, crates delivered %d (%s)   cart-pole %+.1f deg, controller %d calls/s\n" % [
			terrain.tumbles, weld_station.welds, weld_station.delivered, weld_station.phase, rad_to_deg(cp_angle), _controller_rate(bal)] + \
		"hammock sag %.2f m, balls held %d   rope %.0f N max   pulley belt %.3f m, %.1f N" % [
			deformables_station.cloth_sag(), deformables_station.caught, tendon_station.max_rope_force,
			tendon_station.belt().length if tendon_station.belt().is_valid() else 0.0, absf(tendon_station.belt().limit_force) if tendon_station.belt().is_valid() else 0.0]
	_update_guide()

var _rate_prev_calls := 0
var _rate_prev_usec := 0
var _rate := 0
func _controller_rate(bal) -> int:
	var now := Time.get_ticks_usec()
	if now - _rate_prev_usec > 1000000:
		if _rate_prev_usec > 0:
			_rate = int((bal.calls - _rate_prev_calls) * 1e6 / (now - _rate_prev_usec))
		_rate_prev_calls = bal.calls
		_rate_prev_usec = now
	return _rate

func _update_guide() -> void:
	var st: Array = STATIONS[view]
	guide.text = "%s\n%s\n%s" % [st[0], st[1], hover_text]

# What Godot's physics queries see under the mouse: MuJoCo bodies appear as their proxies, whose
# collider is a MujocoBody handle; Godot bodies say what MuJoCo does with them.
func _hover(pos: Vector2) -> void:
	var o := cam.project_ray_origin(pos)
	var q := PhysicsRayQueryParameters3D.create(o, o + cam.project_ray_normal(pos) * 50.0)
	var hit := get_world_3d().direct_space_state.intersect_ray(q)
	var c: Object = hit.get("collider")
	var mj := world.cast_ray(o, o + cam.project_ray_normal(pos) * 50.0)
	var mj_text := ""
	if not mj.is_empty():
		var what: String = ("geom '%s' of " % mj["geom"].name) if mj["geom"] else ""
		what += ("body '%s'" % mj["body"].name) if mj["body"] else str(mj["collider"].name if mj["collider"] else "?")
		mj_text = "   |   MuJoCo ray: %s at %.2f m" % [what, mj["distance"]]
	if c == null:
		hover_text = "hover: nothing"
	elif c is MujocoBody:
		var b := c as MujocoBody
		hover_text = "hover: MuJoCo body '%s' of %s (mass %.2f kg), seen by Godot through its proxy" % [b.name, b.instance.name if b.instance else "?", b.mass]
	elif c is RigidBody3D:
		var adopted := world.get_adopted_bodies().has(c)
		hover_text = "hover: Godot RigidBody3D '%s' (%.2f kg): %s" % [c.name, (c as RigidBody3D).mass,
			"adopted, MuJoCo simulates it now" if adopted else "Godot simulates it; MuJoCo sees a mirror or a coupled spare"]
	elif c is AnimatableBody3D or c is CharacterBody3D:
		hover_text = "hover: Godot %s '%s': mirrored into MuJoCo (kinematic)" % [c.get_class(), c.name]
	elif c is StaticBody3D:
		var shape_kind := ""
		for ch in (c as Node).get_children():
			if ch is CollisionShape3D and ch.shape is ConcavePolygonShape3D:
				shape_kind = ", a triangle mesh"
		hover_text = "hover: Godot StaticBody3D '%s'%s: shared into MuJoCo as static geometry" % [c.name, shape_kind]
	else:
		hover_text = "hover: %s" % c
	hover_text += mj_text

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
	elif e is InputEventMouseMotion:
		_hover(e.position)
	elif e is InputEventKey and e.pressed and not e.echo:
		match e.keycode:
			KEY_0, KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8:
				_view(e.keycode - KEY_0)
			KEY_F1:
				world.debug_draw = 0 if world.debug_draw != 0 else DEBUG_FLAGS
			KEY_P:
				world.paused = not world.paused

func _view(n: int) -> void:
	view = n if n >= 0 and n < STATIONS.size() else 0
	for sign in signs:
		sign.visible = view == 0
	match n:
		1:
			_focus(pen_center(), 3.8, 0.0, -0.75)
		2:
			_focus(Vector3(-0.15, 0.35, -0.3), 2.4, -0.7, -0.4)
		3:
			_focus(go2_pos() + Vector3(0, 0.2, 0), 2.6, 0.5, -0.4)
		4:
			_focus(terrain.global_position + Vector3(0, 0.35, 0), 3.0, 0.55, -0.35)
		5:
			_focus(weld_station.global_position + Vector3(0.15, 0.3, -0.3), 2.0, 0.35, -0.35)
		6:
			_focus(controller_station.global_position + Vector3(0, 0.45, 0), 2.2, 0.0, -0.2)
		7:
			_focus(deformables_station.global_position + Vector3(0, 0.45, 0), 2.6, 0.0, -0.35)
		8:
			_focus(tendon_station.global_position + Vector3(0, 0.7, 0), 2.8, 0.0, -0.25)
		_:
			_focus(Vector3(0, 0.3, -3.0), 11.0, 0.0, -0.62)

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
	r["humanoid_tumbles"] = terrain.tumbles
	r["humanoid_lowest"] = terrain.lowest
	r["welds"] = weld_station.welds
	r["crates_delivered"] = weld_station.delivered
	r["cartpole_max_angle"] = controller_station.balancer.max_angle
	r["cartpole_shoves"] = controller_station.shoves
	r["controller_calls"] = controller_station.balancer.calls
	r["hammock_balls_held"] = deformables_station.caught
	r["hammock_drops"] = deformables_station.drops
	r["jelly_resets"] = deformables_station.jelly_resets
	r["crane_max_swing"] = tendon_station.max_swing
	r["rope_max_force"] = tendon_station.max_rope_force
	r["pulley_resets"] = tendon_station.pulley_resets
	r["pulley_heavy_lowest"] = tendon_station.lowest_heavy
	var ok: bool = cycles >= 3 and in_bin >= 2 and stats["releases"] >= 2 and stats["go2_max_push"] > 0.005 and r["go2_standing"] and stats["crates_moved"] > 0.1 \
		and terrain.tumbles >= 3 and terrain.lowest < 0.45 and weld_station.welds >= 2 and weld_station.delivered >= 1 \
		and controller_station.balancer.max_angle < 0.35 and controller_station.shoves >= 5 \
		and deformables_station.caught >= 2 and deformables_station.jelly_resets >= 3 \
		and tendon_station.max_swing > 0.05 and tendon_station.max_rope_force > 5.0 and tendon_station.lowest_heavy < -0.25
	r["passed"] = ok
	var f := FileAccess.open(smoke_out, FileAccess.WRITE)
	f.store_line(JSON.stringify(r))
	f.close()
	print("RESULT " + JSON.stringify(r))
	get_tree().quit(0 if ok else 1)
