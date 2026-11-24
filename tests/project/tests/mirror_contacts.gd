# SPEC §13 M4 / §6.3: MuJoCo reports no contacts between mirrors and shared static geoms, or between
# two mirrors; mirrors do collide with MuJoCo bodies.
extends TestCase

const BALL := """
<mujoco>
  <worldbody>
    <body name="ball" pos="0 0 1.5"><freejoint/><geom name="ball" type="sphere" size="0.1"/></body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var tick := 0
var mirror_static := 0
var mirror_mirror := 0
var mirror_mujoco := 0

func _body(type: String, shape: Shape3D, pos: Vector3) -> CollisionObject3D:
	var b: CollisionObject3D
	match type:
		"static": b = StaticBody3D.new()
		"rigid": b = RigidBody3D.new()
		_: b = AnimatableBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = shape
	b.add_child(cs)
	b.position = pos
	add_child(b)
	return b

func _ready() -> void:
	_body("static", WorldBoundaryShape3D.new(), Vector3.ZERO) # shared static floor
	var box := BoxShape3D.new()
	_body("rigid", box, Vector3(2, 0.5, 0)) # rests on the Godot floor
	_body("animatable", box, Vector3(0, 0.5, 0)) # two overlapping mirrors
	_body("animatable", box, Vector3(0.3, 0.5, 0))
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Ball"
	inst.model = MujocoModel.from_string(BALL)
	add_child(inst)

func _physics_process(_d: float) -> void:
	tick += 1
	for c in world.get_contact_pairs():
		var a: String = c["geom1"]
		var b: String = c["geom2"]
		var am := a.begins_with("__mirror")
		var bm := b.begins_with("__mirror")
		var as_ := a.begins_with("__static")
		var bs := b.begins_with("__static")
		if (am and bs) or (bm and as_):
			mirror_static += 1
		elif am and bm:
			mirror_mirror += 1
		elif am or bm:
			mirror_mujoco += 1
	if tick >= 120:
		var ball_y: float = inst.body("ball").global_transform.origin.y
		finish(mirror_static == 0 and mirror_mirror == 0 and mirror_mujoco > 0 and absf(ball_y - 1.1) < 0.01, {
			"mirror_static_contacts": mirror_static, "mirror_mirror_contacts": mirror_mirror, "mirror_mujoco_contacts": mirror_mujoco,
			"ball_rests_on_mirror_at": ball_y, "mirrors": world.get_stats()["mirrors"]})
