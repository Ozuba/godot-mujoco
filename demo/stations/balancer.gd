# Balances the cart-pole at the MuJoCo substep rate (500 Hz), not the 60 Hz physics tick: a
# MujocoController's _substep runs between MuJoCo's substeps. LQR gains for this model, from
# MuJoCo's own linearization (mjd_transitionFD, dt 2 ms; Q = diag(10, 100, 1, 5), R = 0.05).
# Thread-safe (it only uses its model's arrays), so it also runs on MuJoCo's worker thread when the
# world is threaded.
extends MujocoController

const K := [-13.753, -99.454, -16.308, -21.637] # [cart x, pole angle, cart velocity, pole rate]

var calls := 0 ## _substep calls, for the HUD's rate display
var max_angle := 0.0 ## largest pole angle seen (radians)

func _init() -> void:
	thread_safe = true

func _substep(model: MujocoModel3D, _dt: float) -> void:
	var q := model.get_qpos()
	var v := model.get_qvel()
	var u := -(K[0] * q[0] + K[1] * q[1] + K[2] * v[0] + K[3] * v[1])
	model.set_ctrl(PackedFloat64Array([u]))
	calls += 1
	max_angle = maxf(max_angle, absf(q[1]))
