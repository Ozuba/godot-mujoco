# Mouse perturbation (MujocoPerturber) and the debugger monitors: Ctrl + drag (real input events)
# lifts a free MuJoCo box to the cursor, pulls the arm's hand, and lifts a Godot rigid box.
extends TestCase

const BOX := """
<mujoco><worldbody>
  <body name="box" pos="0 0 0.05"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="1"/></body>
</worldbody></mujoco>
"""

var world: MujocoWorld
var cam: Camera3D
var pert: MujocoPerturber
var box: MujocoModel3D
var arm: MujocoModel3D
var gbox: RigidBody3D
var tick := 0
var r := {}
var ok := true
var start := Vector3()
var target := Vector3()
var grabbed_signals := 0

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	add_child(world)
	cam = Camera3D.new()
	add_child(cam)
	cam.look_at_from_position(Vector3(0.5, 0.8, 2.4), Vector3(0.5, 0.3, 0))
	cam.current = true
	box = MujocoModel3D.new()
	box.model = MujocoModel.from_string(BOX)
	box.position = Vector3(-0.3, 0, 0)
	add_child(box)
	arm = MujocoModel3D.new()
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	arm.position = Vector3(1.0, 0, -0.4)
	add_child(arm)
	gbox = RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	cs.shape.size = Vector3(0.1, 0.1, 0.1)
	gbox.add_child(cs)
	gbox.mass = 0.5
	gbox.position = Vector3(0.3, 0.05, 0.3)
	add_child(gbox)
	pert = MujocoPerturber.new()
	add_child(pert)
	pert.grabbed.connect(func(_b): grabbed_signals += 1)

func _mouse(pos: Vector2, pressed: bool, ctrl := true) -> void:
	var e := InputEventMouseButton.new()
	e.button_index = MOUSE_BUTTON_LEFT
	e.pressed = pressed
	e.ctrl_pressed = ctrl
	e.position = pos
	e.global_position = pos
	Input.parse_input_event(e)

func _move(pos: Vector2) -> void:
	var e := InputEventMouseMotion.new()
	e.position = pos
	e.global_position = pos
	e.ctrl_pressed = true
	Input.parse_input_event(e)

func _physics_process(_d: float) -> void:
	tick += 1
	match tick:
		30:
			# Monitors (Debugger > Monitors > MuJoCo).
			check("monitors_registered", Performance.has_custom_monitor("MuJoCo/Step") and Performance.has_custom_monitor("MuJoCo/Contacts"))
			check("monitor_step_positive", float(Performance.get_custom_monitor("MuJoCo/Step")) > 0.0, Performance.get_custom_monitor("MuJoCo/Step"))
			check("monitor_instances", int(Performance.get_custom_monitor("MuJoCo/Instances")) == 2, Performance.get_custom_monitor("MuJoCo/Instances"))
			# Without the modifier, nothing is grabbed.
			var p: Vector3 = box.body("box").global_transform.origin
			_mouse(cam.unproject_position(p), true, false)
		31:
			check("no_grab_without_ctrl", not pert.is_dragging())
			_mouse(cam.unproject_position(box.body("box").global_transform.origin), false, false)
		32:
			start = box.body("box").global_transform.origin
			_mouse(cam.unproject_position(start), true)
		33:
			check("grabbed_mujoco_box", pert.is_dragging() and pert.get_grabbed() is MujocoBody, str(pert.get_grabbed()))
			target = start + Vector3(0, 0.4, 0)
			_move(cam.unproject_position(target))
		150:
			var p: Vector3 = box.body("box").global_transform.origin
			# The grabbed point is on the box's face (5 cm from its centre), and the spring holds the
			# box against gravity with a sag of g / w^2 (4 cm at 2.5 Hz).
			check("box_lifted_to_cursor", p.distance_to(pert.get_drag_target()) < 0.12 and p.y > 0.3, p.distance_to(pert.get_drag_target()))
			check("force_close_to_weight", absf(pert.get_drag_force().y - 9.81) < 2.0, pert.get_drag_force().y)
			_mouse(cam.unproject_position(target), false)
		151:
			check("released", not pert.is_dragging() and pert.get_drag_force() == Vector3())
		200:
			# The arm, held by stiff position servos: the pull is applied and the link gives way a little.
			start = arm.body("hand").global_transform.origin
			pert.grab_at(cam.unproject_position(start))
			r["arm_grabbed"] = str(pert.get_grabbed().name if pert.get_grabbed() is MujocoBody else pert.get_grabbed())
			check("grabbed_arm_link", pert.get_grabbed() is MujocoBody)
			pert.drag_to(cam.unproject_position(start + Vector3(-0.3, 0, 0)))
		320:
			var moved: float = start.distance_to(arm.body("hand").global_transform.origin)
			check("arm_pulled", moved > 0.002 and pert.get_drag_force().length() > 20.0, [moved, pert.get_drag_force().length()])
			pert.release()
		330:
			start = gbox.global_position
			check("grabbed_godot_box", pert.grab_at(cam.unproject_position(start)) and pert.get_grabbed() == gbox)
			pert.drag_to(cam.unproject_position(start + Vector3(0, 0.3, 0)))
		450:
			check("godot_box_lifted", gbox.global_position.y > 0.2, gbox.global_position.y)
			pert.release()
			check("grabbed_signals", grabbed_signals == 3, grabbed_signals)
			finish(ok, r)
