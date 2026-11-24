# SPEC §13 M3: a Godot raycast hits a moving arm link and returns its MujocoBody handle.
extends TestCase

var world: MujocoWorld
var arm: MujocoModel3D
var home: PackedFloat64Array
var tick := 0
var rays := 0
var arm_hits := 0
var link_hits := 0
var start := Vector3()
var travel := 0.0
var hit_names := {}

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	add_child(arm)
	home = arm.get_ctrl()

func _physics_process(_d: float) -> void:
	tick += 1
	var u := home.duplicate()
	u[0] += 1.2 * sin(TAU * 0.5 * tick / 60.0) # swing about the base
	arm.set_ctrl(u)
	var target: Vector3 = arm.body("hand").global_transform.origin
	if tick == 1:
		start = target
	travel = maxf(travel, start.distance_to(target))
	if tick > 20:
		# A ray from above the link straight down through its origin.
		var q := PhysicsRayQueryParameters3D.create(target + Vector3(0, 0.4, 0), target - Vector3(0, 0.2, 0))
		var hit := get_world_3d().direct_space_state.intersect_ray(q)
		rays += 1
		if hit and hit.collider is MujocoBody and hit.collider.instance == arm:
			arm_hits += 1
			hit_names[hit.collider.name] = hit_names.get(hit.collider.name, 0) + 1
			if hit.collider == arm.body("hand") or hit.collider.name in ["hand", "left_finger", "right_finger", "link7"]:
				link_hits += 1
	if tick >= 200:
		var s := world.get_stats()
		finish(rays > 0 and arm_hits >= int(0.9 * rays) and travel > 0.2 and int(s["proxies"]) > 0, {
			"rays": rays, "arm_hits": arm_hits, "hit_bodies": hit_names, "hand_travel": travel, "proxies": s["proxies"],
			"physics_engine": ProjectSettings.get_setting("physics/3d/physics_engine")})
