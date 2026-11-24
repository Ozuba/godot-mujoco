# SPEC §13 M5: the arm grasps a Jolt RigidBody3D box inside its interaction volume and lifts it; the
# released box comes to rest in Godot physics. Momentum is conserved across each handover; no
# recompiles happen.
extends TestCase

var world: MujocoWorld
var arm: MujocoModel3D
var box: RigidBody3D
var pedestal: StaticBody3D
var home: PackedFloat64Array
var tick := 0
var phase := "settle"
var phase_tick := 0
var r := {}
var ok := true
var rec0 := -1
var handovers: Array = []
var y_grasp := 0.0
var max_lift := 0.0
var grasp_center := Vector3()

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
	world.body_adopted.connect(func(b): handovers.append(world.get_last_handover()))
	world.body_released.connect(func(b): handovers.append(world.get_last_handover()))
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	arm.interaction_radius = 0.05
	add_child(arm)
	home = arm.get_ctrl()

func _set_ctrl(changes: Dictionary) -> void:
	var u := home.duplicate()
	for k in changes:
		u[k] = changes[k]
	arm.set_ctrl(u)

func _physics_process(_d: float) -> void:
	tick += 1
	phase_tick += 1
	match phase:
		"settle":
			if tick == 20:
				# A pedestal under the open fingertips (shared static geometry: one recompile).
				var lf: Transform3D = arm.body("left_finger").global_transform
				var rf: Transform3D = arm.body("right_finger").global_transform
				var hand: Transform3D = arm.body("hand").global_transform
				var approach: Vector3 = hand.basis.z.normalized() # the fingers point along the hand's z
				grasp_center = (lf.origin + rf.origin) * 0.5 + approach * 0.045
				pedestal = StaticBody3D.new()
				var ps := CollisionShape3D.new()
				var pshape := BoxShape3D.new()
				pshape.size = Vector3(0.1, grasp_center.y - 0.015, 0.1)
				ps.shape = pshape
				pedestal.add_child(ps)
				pedestal.position = Vector3(grasp_center.x, (grasp_center.y - 0.015) * 0.5, grasp_center.z)
				add_child(pedestal)
				rec0 = world.get_stats()["recompiles"]
			elif tick > 20 and box == null and int(world.get_stats()["recompiles"]) > rec0 and not world.get_stats()["compiling"]:
				# The pedestal is in MuJoCo: put a small box on it, between the fingertips.
				box = RigidBody3D.new()
				box.name = "Box"
				box.mass = 0.05
				var cs := CollisionShape3D.new()
				var shape := BoxShape3D.new()
				shape.size = Vector3(0.03, 0.03, 0.03)
				cs.shape = shape
				box.add_child(cs)
				box.physics_material_override = PhysicsMaterial.new()
				box.physics_material_override.friction = 1.5
				box.position = grasp_center
				add_child(box)
				r["box_start_y"] = grasp_center.y
				rec0 = world.get_stats()["recompiles"]
				phase_tick = 0
			elif box != null and phase_tick == 30:
				check("adopted_in_volume", world.get_adopted_bodies().has(box), world.get_adopted_bodies().size())
				check("box_rests_between_fingers", absf(box.global_position.y - grasp_center.y) < 0.005, box.global_position.y - grasp_center.y)
				phase = "close"
				phase_tick = 0
		"close":
			_set_ctrl({7: 0.0}) # close the gripper
			if phase_tick == 60:
				y_grasp = box.global_position.y
				phase = "lift"
				phase_tick = 0
		"lift":
			_set_ctrl({7: 0.0, 1: home[1] - 0.45 * minf(1.0, phase_tick / 60.0)}) # shoulder back: the hand rises
			max_lift = maxf(max_lift, box.global_position.y - y_grasp)
			if phase_tick == 120:
				check("lifted", max_lift > 0.08, max_lift)
				check("held_while_lifted", world.get_adopted_bodies().has(box) and box.freeze)
				phase = "swing"
				phase_tick = 0
		"swing":
			_set_ctrl({7: 0.0, 1: home[1] - 0.45, 0: home[0] + 1.2 * minf(1.0, phase_tick / 60.0)})
			if phase_tick == 90:
				phase = "drop"
				phase_tick = 0
		"drop":
			_set_ctrl({7: 255.0, 1: home[1] - 0.45, 0: home[0] + 1.2})
			if phase_tick == 300:
				check("released_to_godot", not world.get_adopted_bodies().has(box) and not box.freeze)
				check("rests_on_godot_floor", absf(box.global_position.y - 0.015) < 0.005, box.global_position.y)
				check("at_rest", box.linear_velocity.length() < 0.01, box.linear_velocity.length())
				check("no_recompiles", int(world.get_stats()["recompiles"]) == rec0, int(world.get_stats()["recompiles"]) - rec0)
				var adopt_err := 0.0
				var release_err := 0.0
				for h in handovers:
					var e: float = maxf(h["linear_rel_error"], h["angular_rel_error"])
					if h["direction"] == "godot_to_mujoco":
						adopt_err = maxf(adopt_err, e)
					else:
						release_err = maxf(release_err, e)
				r["handovers"] = handovers.size()
				check("momentum_godot_to_mujoco", handovers.size() >= 2 and adopt_err < 1e-9, adopt_err)
				check("momentum_mujoco_to_godot", release_err < 1e-6, release_err)
				r["engine"] = ProjectSettings.get_setting("physics/3d/physics_engine")
				finish(ok, r)
