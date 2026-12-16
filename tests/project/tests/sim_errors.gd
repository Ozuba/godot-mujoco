# D78: MuJoCo errors and divergence are recoverable.
#   --case=fatal           an arena overflow mid-step: simulation_error, reset to the initial state, halted;
#                          MujocoWorld.reset() resumes. Without the guard this crashes the process.
#   --case=fatal_threaded  the same with threaded stepping (the error happens on the worker)
#   --case=diverge         a huge joint velocity: MuJoCo resets, the world restarts from the instance's
#                          initial joint positions (not qpos0), simulation_warning, not halted; twice
extends TestCase

const BOXES := 50

var world: MujocoWorld
var inst: MujocoModel3D
var errors: Array[String] = []
var warnings := {}
var phase := 0
var ticks := 0
var halt_time := 0.0
var data := {}
var initial_qpos := PackedFloat64Array()

func _boxes_xml() -> String:
	var bodies := ""
	for i in BOXES:
		bodies += '<body pos="%f %f %f"><freejoint/><geom type="box" size=".05 .05 .05"/></body>' % [
			(i % 5) * 0.11, (i / 5 % 5) * 0.11, 0.3 + 0.11 * (i / 25)]
	return '<mujoco><worldbody><geom type="plane" size="5 5 .1"/>%s</worldbody></mujoco>' % bodies

const PENDULUM := """
<mujoco><worldbody><body name="bob">
  <joint name="hinge" type="hinge" axis="0 1 0"/>
  <geom type="capsule" fromto="0 0 0 0 0 -1" size="0.02" contype="0" conaffinity="0"/>
</body></worldbody></mujoco>
"""

func _ready() -> void:
	world = MujocoWorld.new()
	world.simulation_error.connect(func(m: String) -> void: errors.append(m))
	world.simulation_warning.connect(func(w: int, c: int) -> void: warnings[w] = warnings.get(w, 0) + c)
	inst = MujocoModel3D.new()
	match arg("case"):
		"fatal", "fatal_threaded":
			world.threaded = arg("case") == "fatal_threaded"
			world.arena_size = 170 * 1024 # overflows MuJoCo's stack when the boxes land (calibrated with mujoco 4.0.1)
			inst.model = MujocoModel.from_string(_boxes_xml())
		"diverge":
			inst.model = MujocoModel.from_string(PENDULUM)
			inst.initial_joint_positions = {"hinge": 0.3}
		_:
			finish(false, {"error": "unknown --case"})
			return
	add_child(world)
	add_child(inst)
	initial_qpos = inst.get_qpos() # compiled on demand: the placed initial state, before any step

func _max_diff(a: PackedFloat64Array, b: PackedFloat64Array) -> float:
	if a.size() != b.size():
		return INF
	var m := 0.0
	for i in a.size():
		m = maxf(m, absf(a[i] - b[i]))
	return m

func _physics_process(_delta: float) -> void:
	if _done:
		return
	ticks += 1
	if arg("case") == "diverge":
		_diverge()
	else:
		_fatal()

func _fatal() -> void:
	var t := world.get_sim_time()
	match phase:
		0:
			if errors.size() > 0:
				phase = 1
				halt_time = t
				ticks = 0
			elif t > 5.0:
				finish(false, {"error": "no simulation_error within 5 s", "stats": world.get_stats()})
		1:
			if ticks < 10:
				return
			data["error_message"] = errors[0].get_slice("\n", 0)
			data["halted"] = world.is_halted()
			data["time_frozen"] = world.get_sim_time() == halt_time
			data["qpos_reset_error"] = _max_diff(inst.get_qpos(), initial_qpos)
			data["qvel_max"] = Array(inst.get_qvel()).reduce(func(a, v): return maxf(a, absf(v)), 0.0)
			data["errors_while_halted"] = errors.size()
			world.reset()
			data["halted_after_reset"] = world.is_halted()
			halt_time = world.get_sim_time()
			phase = 2
			ticks = 0
		2:
			if ticks < 10:
				return
			data["resumed"] = world.get_sim_time() > halt_time
			data["stats_errors"] = world.get_stats().get("simulation_errors")
			data["initial_qpos_size"] = initial_qpos.size()
			var ok: bool = initial_qpos.size() == 7 * BOXES and data["halted"] and data["time_frozen"] and data["qpos_reset_error"] < 1e-9 \
					and data["qvel_max"] == 0.0 and data["errors_while_halted"] == 1 \
					and not data["halted_after_reset"] and data["resumed"] and data["error_message"].contains("mj_stackAlloc")
			finish(ok, data)

func _diverge() -> void:
	var j := inst.joint("hinge")
	if not j.is_valid():
		return
	match phase:
		0, 2:
			if ticks < 5:
				return
			j.velocity = 1e12 # beyond MuJoCo's mjMAXVAL: the next step resets
			phase += 1
			ticks = 0
		1, 3:
			if ticks < 2:
				return
			data["position_%d" % phase] = j.position
			data["velocity_%d" % phase] = j.velocity
			phase += 1
			ticks = 0
			if phase == 4:
				var bad := 0
				for w in [MujocoWorld.WARNING_BAD_QPOS, MujocoWorld.WARNING_BAD_QVEL, MujocoWorld.WARNING_BAD_QACC]:
					bad += world.get_warning_count(w)
				data["bad_state_warnings"] = bad
				data["signalled"] = warnings
				data["halted"] = world.is_halted()
				# Restarted from initial_joint_positions (0.3), not MuJoCo's qpos0 (0), and still running:
				# two ticks of a pendulum released at rest move it by much less than 0.01 rad.
				var ok: bool = absf(data["position_1"] - 0.3) < 0.01 and absf(data["position_3"] - 0.3) < 0.01 \
						and absf(data["velocity_1"]) < 1.0 and bad == 2 and not data["halted"] and errors.is_empty()
				finish(ok, data)
