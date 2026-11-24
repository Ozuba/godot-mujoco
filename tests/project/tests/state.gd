# SPEC §13 M2: loading a saved state and replaying the same controls reproduces the trajectory
# bit for bit.
extends TestCase

var world: MujocoWorld
var inst: MujocoModel3D
var tick := 0
var saved: PackedByteArray
var first: Array[PackedFloat64Array] = []
var second: Array[PackedFloat64Array] = []
var replaying := false

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "go2"
	inst.model = load(ModelsCommon.MODELS["go2"]["path"])
	inst.keyframe = "home"
	add_child(inst)

func _controls(k: int) -> PackedFloat64Array:
	var u := PackedFloat64Array()
	u.resize(12)
	for i in 12:
		u[i] = 8.0 * sin(0.1 * k + i)
	return u

func _physics_process(_d: float) -> void:
	tick += 1
	var q := inst.get_qpos()
	q.append_array(inst.get_qvel())
	if tick == 60:
		saved = world.save_state()
	elif tick > 60:
		(second if replaying else first).append(q)
	if tick == 120 and not replaying:
		replaying = true
		var err := world.load_state(saved)
		tick = 60
		inst.set_ctrl(_controls(tick))
		if err != OK:
			finish(false, {"error": "load_state failed: %d" % err})
		return
	if tick == 120 and replaying:
		var identical := first.size() == second.size()
		var max_diff := 0.0
		for i in mini(first.size(), second.size()):
			identical = identical and first[i] == second[i]
			for j in first[i].size():
				max_diff = maxf(max_diff, absf(first[i][j] - second[i][j]))
		# A state from another world is rejected.
		var other := MujocoModel3D.new()
		other.model = MujocoModel.from_string("<mujoco><worldbody><body><freejoint/><geom size='0.1'/></body></worldbody></mujoco>")
		other.position = Vector3(5, 1, 0)
		add_child(other)
		inst.get_qpos() # recompiles with the extra instance
		var rejected := world.load_state(saved) != OK
		finish(identical and rejected, {"ticks_replayed": second.size(), "bit_identical": identical, "max_diff": max_diff,
			"state_bytes": saved.size(), "other_world_rejected": rejected})
		return
	inst.set_ctrl(_controls(tick))
