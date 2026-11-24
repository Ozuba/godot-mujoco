# SPEC §13 M4: an AnimatableBody3D door pushes a free MuJoCo object.
extends TestCase

const BOX := """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="box" pos="0 0 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var door: AnimatableBody3D
var tick := 0
var start := Vector3()
var max_overlap := 0.0

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Crate"
	inst.model = MujocoModel.from_string(BOX)
	add_child(inst)
	door = AnimatableBody3D.new()
	door.name = "Door"
	var cs := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.1, 1.0, 1.2) # thin in x, sliding along +x
	cs.shape = shape
	door.add_child(cs)
	door.position = Vector3(-0.8, 0.5, 0)
	add_child(door)

func _physics_process(delta: float) -> void:
	tick += 1
	if tick == 1:
		start = inst.body("box").global_transform.origin
	door.position.x += 0.5 * delta # scripted, synced to physics like any AnimatableBody3D
	var box_x: float = inst.body("box").global_transform.origin.x
	# The door's face is at door.x + 0.05, the box's back at box_x - 0.1.
	max_overlap = maxf(max_overlap, (door.position.x + 0.05) - (box_x - 0.1))
	if tick >= 240:
		var moved: float = inst.body("box").global_transform.origin.x - start.x
		finish(moved > 0.6 and max_overlap < 0.03 and int(world.get_stats()["mirrors"]) == 1, {
			"box_pushed": moved, "door_travel": door.position.x + 0.8, "max_overlap": max_overlap, "mirrors": world.get_stats()["mirrors"]})
