# SPEC §13 M3: a Jolt ball rolled into the arm bounces off it (run with the separate physics thread
# off and on; the runner selects Jolt through override.cfg).
extends TestCase

var world: MujocoWorld
var arm: MujocoModel3D
var ball: RigidBody3D
var tick := 0
var min_x := INF
var max_vx_after := -INF
var bounced := false

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	add_child(world)
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	add_child(arm)
	ball = RigidBody3D.new()
	ball.mass = 0.2
	var bs := CollisionShape3D.new()
	var sphere := SphereShape3D.new()
	sphere.radius = 0.05
	bs.shape = sphere
	ball.add_child(bs)
	ball.position = Vector3(0.9, 0.05, 0.0)
	ball.linear_velocity = Vector3(-3.0, 0, 0) # rolling towards the arm's base
	ball.physics_material_override = PhysicsMaterial.new()
	ball.physics_material_override.bounce = 0.5
	add_child(ball)

func _physics_process(_d: float) -> void:
	tick += 1
	min_x = minf(min_x, ball.global_position.x)
	if tick > 5 and ball.linear_velocity.x > 0.2:
		bounced = true
	max_vx_after = maxf(max_vx_after, ball.linear_velocity.x)
	if tick >= 120:
		finish(bounced and min_x > -0.05, {"bounced": bounced, "closest_x": min_x, "max_vx_back": max_vx_after,
			"final_x": ball.global_position.x, "engine": ProjectSettings.get_setting("physics/3d/physics_engine"),
			"separate_thread": ProjectSettings.get_setting("physics/3d/run_on_separate_thread")})
