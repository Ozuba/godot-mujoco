# SPEC §13 M6: threaded stepping behaves identically apart from the documented extra tick of lag.
# Two worlds (own World3Ds) get the same open-loop controls; the threaded one's states are the
# unthreaded one's one tick later, bit for bit. Also: a per-tick cost comparison.
extends TestCase

const TICKS := 240

var worlds: Array[MujocoWorld] = []
var insts: Array[MujocoModel3D] = []
var rows := [[], []]
var tick := 0
var main_us := [[], []]

func _make(threaded: bool) -> void:
	var vp := SubViewport.new()
	vp.own_world_3d = true
	add_child(vp)
	var w := MujocoWorld.new()
	w.threaded = threaded
	vp.add_child(w)
	var i := MujocoModel3D.new()
	i.name = "go2"
	i.model = load(ModelsCommon.MODELS["go2"]["path"])
	i.keyframe = "home"
	vp.add_child(i)
	worlds.append(w)
	insts.append(i)

func _ready() -> void:
	_make(false)
	_make(true)

func _controls(k: int) -> PackedFloat64Array:
	var u := PackedFloat64Array()
	u.resize(12)
	for j in 12:
		u[j] = 6.0 * sin(0.07 * k + j)
	return u

func _physics_process(_d: float) -> void:
	tick += 1
	for w in 2:
		rows[w].append(insts[w].get_qpos())
		insts[w].set_ctrl(_controls(tick))
		main_us[w].append(float(worlds[w].get_stats()["tick_time_usec"]))
	if tick >= TICKS:
		# threaded[k] (results of the step that ran during tick k-1) == unthreaded[k-1]
		var identical := true
		var max_diff := 0.0
		for k in range(2, TICKS):
			var a: PackedFloat64Array = rows[1][k]
			var b: PackedFloat64Array = rows[0][k - 1]
			identical = identical and a == b
			for j in a.size():
				max_diff = maxf(max_diff, absf(a[j] - b[j]))
		var same_tick_diff := 0.0
		for j in rows[0][TICKS - 1].size():
			same_tick_diff = maxf(same_tick_diff, absf(rows[1][TICKS - 1][j] - rows[0][TICKS - 1][j]))
		main_us[0].sort()
		main_us[1].sort()
		finish(identical, {"identical_with_one_tick_lag": identical, "max_diff": max_diff, "same_tick_diff": same_tick_diff,
			"median_main_thread_tick_us_unthreaded": main_us[0][main_us[0].size() / 2],
			"median_main_thread_tick_us_threaded": main_us[1][main_us[1].size() / 2]})
