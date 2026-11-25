# Static geometry inside MuJoCo models (geoms on an MJCF's worldbody): Godot bodies land on it and
# raycasts hit it, as with any other MuJoCo body (DECISIONS.md D55).
#   --coupling=0|1
extends TestCase

const TABLE := """
<mujoco><worldbody>
  <geom name="table" type="box" size="0.4 0.4 0.05" pos="0 0 0.5"/>
</worldbody></mujoco>
"""

var world: MujocoWorld
var table: MujocoModel3D
var ball: RigidBody3D
var tick := 0

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.coupling = int(arg("coupling", "1"))
	add_child(world)
	table = MujocoModel3D.new()
	table.model = MujocoModel.from_string(TABLE)
	add_child(table)
	ball = RigidBody3D.new()
	ball.mass = 0.5
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = 0.05
	ball.add_child(cs)
	ball.position = Vector3(0.1, 1.0, 0.1)
	add_child(ball)

func _physics_process(_d: float) -> void:
	tick += 1
	if tick < 120:
		return
	var q := PhysicsRayQueryParameters3D.create(Vector3(-0.2, 2.0, -0.2), Vector3(-0.2, -1.0, -0.2))
	q.exclude = [ball.get_rid()]
	var hit := get_viewport().find_world_3d().direct_space_state.intersect_ray(q)
	var hit_y: float = hit.get("position", Vector3(0, -9, 0)).y
	var on_table := absf(ball.global_position.y - 0.6) < 0.02 # table top 0.55 + radius 0.05
	finish(on_table and absf(hit_y - 0.55) < 0.01, {"coupling": world.coupling, "ball_y": ball.global_position.y,
		"ray_hit_y": hit_y, "ray_collider": str(hit.get("collider")), "proxies": world.get_stats()["proxies"]})
