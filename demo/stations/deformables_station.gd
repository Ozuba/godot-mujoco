# Deformables: a cloth hammock (2D flex) catches MuJoCo balls, and a soft cube (3D flex) drops onto a
# height-field mound. Both are drawn every tick from MuJoCo's vertex positions, and Godot sees them:
# the cloth through its flex proxy, the mound as a static triangle mesh. Throw balls at them.
extends Node3D

const BALL_SECONDS := 2.5
const JELLY_SECONDS := 7.0

@onready var hammock: MujocoModel3D = $Hammock
@onready var jelly: MujocoModel3D = $Jelly

var t_ball := 0.0
var t_jelly := 0.0
var next_ball := 0
var drops := 0
var jelly_resets := 0
var caught := 0 ## most balls resting in the cloth at once (shown by the HUD, checked by the smoke run)

func _physics_process(delta: float) -> void:
	t_ball += delta
	t_jelly += delta
	if t_ball >= BALL_SECONDS:
		t_ball = 0.0
		# Lift one ball back above the hammock (free bodies are writable: a teleport).
		var b := hammock.body("ball%d" % next_ball)
		if b.is_valid():
			var offset := Vector3(randf_range(-0.15, 0.15), 0.6 + 0.1 * next_ball, randf_range(-0.15, 0.15))
			b.global_transform = Transform3D(Basis(), hammock.global_position + Vector3(0, 0.7, 0) + offset)
			b.linear_velocity = Vector3.ZERO
			b.angular_velocity = Vector3.ZERO
			drops += 1
		next_ball = (next_ball + 1) % 3
	if t_jelly >= JELLY_SECONDS:
		t_jelly = 0.0
		jelly.reset() # back to the start pose above the mound
		jelly_resets += 1
	var now := 0
	for i in 3:
		var b := hammock.body("ball%d" % i)
		if b.is_valid():
			var y := b.global_transform.origin.y - hammock.global_position.y
			if y > 0.25 and y < 0.68 and b.linear_velocity.length() < 0.05:
				now += 1 # held by the cloth: above the floor, below the posts' tops
	caught = maxi(caught, now)

## Height of the cloth's lowest vertex body above the floor (the sag under the balls).
func cloth_sag() -> float:
	var lowest := INF
	for i in 81:
		var b := hammock.body("net_%d" % i)
		if b.is_valid():
			lowest = minf(lowest, b.global_transform.origin.y - hammock.global_position.y)
	return 0.7 - lowest if lowest < INF else 0.0
