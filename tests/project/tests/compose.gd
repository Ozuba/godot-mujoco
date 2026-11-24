# SPEC §13 M2: an arm with a gripper composed in Godot (panda_nohand + hand, nested through a
# MujocoAttachment3D) behaves like the hand-merged MJCF (panda.xml) in MuJoCo.
# Writes qpos (joint1..7, finger_joint1, finger_joint2) per tick to --bin; tests/reference.py
# --mode compose replays panda.xml with the same controls.
extends TestCase

const TICKS := 300
const DIR := "res://models/menagerie/franka_emika_panda/"

var world: MujocoWorld
var arm: MujocoModel3D
var gripper: MujocoModel3D
var tick := 0
var rows: Array[PackedFloat64Array] = []
var ranges: Array[Vector2] = []
var home_ctrl: PackedFloat64Array

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load(DIR + "panda_nohand.mjcf")
	arm.keyframe = "home"
	add_child(arm)
	var mount := MujocoAttachment3D.new()
	mount.name = "HandMount"
	mount.body = "link7"
	# panda.xml mounts the hand at pos (0, 0, 0.107), quat (0.9238795, 0, 0, -0.3826834); hand.xml's
	# hand body already turns 180 degrees about z, so the offset turns +135 degrees.
	mount.offset_transform = Transform3D(Basis(Vector3(0, 0, 1), deg_to_rad(135.0)), Vector3(0, 0, 0.107))
	arm.add_child(mount)
	gripper = MujocoModel3D.new()
	gripper.name = "Gripper"
	gripper.model = load(DIR + "hand.mjcf")
	gripper.initial_joint_positions = {"finger_joint1": 0.04, "finger_joint2": 0.04}
	mount.add_child(gripper)
	for n in arm.model.get_actuator_names():
		ranges.append(arm.actuator(n).control_range)
	home_ctrl = arm.get_ctrl()
	rows.append(_row())
	_control(0)

func _row() -> PackedFloat64Array:
	var r := arm.get_qpos()
	r.append_array(gripper.get_qpos())
	return r

# Must match control() in tests/reference.py (panda).
func _control(k: int) -> void:
	var t := k / 60.0
	var u := PackedFloat64Array()
	u.resize(7)
	for i in 7:
		u[i] = clampf(home_ctrl[i] + 0.3 * sin(TAU * 0.5 * t + i), ranges[i].x, ranges[i].y)
	arm.set_ctrl(u)
	gripper.actuator("actuator8").control = clampf(127.5 + 127.5 * sin(TAU * 0.25 * t), 0.0, 255.0)

func _physics_process(_d: float) -> void:
	tick += 1
	rows.append(_row())
	_control(tick)
	if tick >= TICKS:
		var f := FileAccess.open(arg("bin"), FileAccess.WRITE)
		for r in rows:
			for x in r:
				f.store_double(x)
		f.close()
		finish(true, {"nq": rows[0].size(), "ticks": tick, "gripper_prefix": gripper.get_full_name(""),
			"hand_attached": gripper.body("hand").is_valid()})
