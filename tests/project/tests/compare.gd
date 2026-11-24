# SPEC §13 M1: Menagerie models under the same controls match MuJoCo's own stepping.
# Runs --model=<panda|go2> for 5 s with a deterministic control law, writes qpos per tick to
# --bin (float64: nticks+1 rows of nq) and the compiled world to --export (save_mjcf).
# tests/reference.py replays the same controls with the official MuJoCo bindings and compares.
extends TestCase

const TICKS := 300

var inst: MujocoModel3D
var world: MujocoWorld
var key := ""
var ranges: Array[Vector2] = []
var home_ctrl: PackedFloat64Array
var home_qpos: PackedFloat64Array
var tick := 0
var rows: Array[PackedFloat64Array] = []

# Must match control() in tests/reference.py exactly.
func control(k: int, q: PackedFloat64Array, v: PackedFloat64Array) -> PackedFloat64Array:
	var t := k / 60.0
	var u := PackedFloat64Array()
	u.resize(ranges.size())
	for i in ranges.size():
		var c := 0.0
		if key == "panda":
			if i < 7:
				c = home_ctrl[i] + 0.3 * sin(TAU * 0.5 * t + i)
			else:
				c = 127.5 + 127.5 * sin(TAU * 0.25 * t)
		else:
			var target := home_qpos[7 + i] + 0.2 * sin(TAU * 1.0 * t + i)
			c = 40.0 * (target - q[7 + i]) - 1.0 * v[6 + i]
		u[i] = clampf(c, ranges[i].x, ranges[i].y)
	return u

func _ready() -> void:
	key = arg("model", "panda")
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = key
	inst.model = load(ModelsCommon.MODELS[key]["path"])
	inst.keyframe = "home"
	add_child(inst)
	for n in inst.model.get_actuator_names():
		ranges.append(inst.actuator(n).control_range)
	home_ctrl = inst.get_ctrl()
	home_qpos = inst.get_qpos()
	rows.append(inst.get_qpos())
	inst.set_ctrl(control(0, inst.get_qpos(), inst.get_qvel()))
	var exp := arg("export")
	if exp != "":
		world.save_mjcf(exp)

func _physics_process(_d: float) -> void:
	tick += 1
	var q := inst.get_qpos()
	rows.append(q)
	inst.set_ctrl(control(tick, q, inst.get_qvel()))
	if tick >= TICKS:
		var f := FileAccess.open(arg("bin"), FileAccess.WRITE)
		for r in rows:
			for x in r:
				f.store_double(x)
		f.close()
		var s := world.get_stats()
		finish(true, {"model": key, "nq": q.size(), "ticks": tick, "sim_time": world.get_sim_time(),
			"substeps_total": s["substeps_total"], "bin": arg("bin")})
