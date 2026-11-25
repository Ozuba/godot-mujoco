# Controller: a cart-pole kept upright by a MujocoController (Balancer) running LQR at 500 Hz.
# Every few seconds the pole gets a shove; Ctrl + drag it yourself (the MujocoPerturber).
extends Node3D

const SHOVE_SECONDS := 4.0

@onready var cartpole: MujocoModel3D = $CartPole
@onready var balancer: MujocoController = $CartPole/Balancer

var t := 0.0
var shoves := 0
var shove_ticks := 0
var shove_dir := 1.0

func _physics_process(delta: float) -> void:
	t += delta
	if t >= SHOVE_SECONDS:
		t = 0.0
		shoves += 1
		shove_ticks = 6
		shove_dir = -shove_dir
	if shove_ticks > 0:
		shove_ticks -= 1
		# A 1 N push on the pole tip along the rail, for a tenth of a second (each call acts on the next tick).
		var pole := cartpole.body("pole")
		var tip := pole.global_transform * Vector3(0, 0, 0.6)
		pole.apply_force(pole.global_transform.basis.x * 1.0 * shove_dir, tip)

func angle() -> float:
	var q := cartpole.get_qpos()
	return q[1] if q.size() > 1 else 0.0
