# SPEC §13 M2: a _substep PD controller runs at 500 Hz and matches the same controller run inside
# MuJoCo (mjcb_control). Writes the Go2's qpos per tick to --bin; tests/reference.py --mode
# controller replays it with the official bindings.
extends TestCase

const TICKS := 300

class PD extends MujocoController:
	var world: MujocoWorld
	var home: PackedFloat64Array
	var ranges: Array[Vector2] = []
	var calls := 0
	# Must match pd() in tests/reference.py.
	func _substep(model: MujocoModel3D, _dt: float) -> void:
		calls += 1
		var t := world.get_sim_time()
		var q := model.get_qpos()
		var v := model.get_qvel()
		var u := PackedFloat64Array()
		u.resize(12)
		for i in 12:
			var target := home[7 + i] + 0.2 * sin(TAU * 1.0 * t + i)
			u[i] = clampf(60.0 * (target - q[7 + i]) - 2.0 * v[6 + i], ranges[i].x, ranges[i].y)
		model.set_ctrl(u)

var world: MujocoWorld
var inst: MujocoModel3D
var pd: PD
var tick := 0
var rows: Array[PackedFloat64Array] = []

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "go2"
	inst.model = load(ModelsCommon.MODELS["go2"]["path"])
	inst.keyframe = "home"
	add_child(inst)
	pd = PD.new()
	pd.world = world
	pd.home = inst.get_qpos()
	for n in inst.model.get_actuator_names():
		pd.ranges.append(inst.actuator(n).control_range)
	inst.add_child(pd)
	rows.append(inst.get_qpos())

func _physics_process(_d: float) -> void:
	tick += 1
	rows.append(inst.get_qpos())
	if tick >= TICKS:
		var f := FileAccess.open(arg("bin"), FileAccess.WRITE)
		for r in rows:
			for x in r:
				f.store_double(x)
		f.close()
		var s := world.get_stats()
		# One call per substep: 2500 substeps in 5 s at 2 ms.
		finish(pd.calls == int(s["substeps_total"]), {"controller_calls": pd.calls, "substeps": s["substeps_total"],
			"rate_hz": pd.calls / world.get_sim_time(), "base_height": inst.body("base").global_transform.origin.y})
