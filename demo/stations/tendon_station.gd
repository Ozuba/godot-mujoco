# Tendons & mocap: a crane hook (a mocap body, moved from this script) carries a load on a rope (a
# spatial tendon with a length limit) and a cable (a 1D flex pinned to the hook); an Atwood machine
# hangs two weights on one tendon wrapped over a wheel. MujocoTendon reports length and forces.
extends Node3D

const HOOK_RADIUS := 0.4
const HOOK_PERIOD := 6.0
const PULLEY_SECONDS := 4.5

@onready var crane: MujocoModel3D = $Crane
@onready var pulley: MujocoModel3D = $Pulley

var t := 0.0
var t_pulley := 0.0
var pulley_resets := 0
var max_swing := 0.0 ## how far the load has trailed the hook horizontally
var max_rope_force := 0.0
var lowest_heavy := 0.0 ## the heavy weight's lowest slide position since start
var hook_basis := Basis() ## the hook's orientation at the start, turned as it circles
var started := false

func _physics_process(delta: float) -> void:
	t += delta
	t_pulley += delta
	# The hook circles the mast with a slow bob: written as a pose, MuJoCo moves the mocap body there.
	# The model puts the hook at angle 90 degrees (-z of the mast); the circle starts there.
	var a := TAU * t / HOOK_PERIOD
	var hook := crane.body("hook")
	if hook.is_valid():
		if not started:
			started = true
			hook_basis = hook.global_transform.basis
		var ang := a + PI / 2.0
		var local := Vector3(HOOK_RADIUS * cos(ang), 1.4 + 0.08 * sin(2.0 * a), -HOOK_RADIUS * sin(ang))
		hook.global_transform = Transform3D(Basis(Vector3.UP, a) * hook_basis, crane.global_transform * local)
		var load := crane.body("load")
		var d := load.global_transform.origin - hook.global_transform.origin
		max_swing = maxf(max_swing, Vector2(d.x, d.z).length())
		max_rope_force = maxf(max_rope_force, absf(crane.tendon("rope").limit_force))
	if t_pulley >= PULLEY_SECONDS:
		t_pulley = 0.0
		pulley.reset()
		pulley_resets += 1
	var heavy := pulley.joint("heavy")
	if heavy.is_valid():
		lowest_heavy = minf(lowest_heavy, heavy.position)

func belt() -> MujocoTendon:
	return pulley.tendon("belt")
