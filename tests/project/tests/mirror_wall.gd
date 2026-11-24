# SPEC §13 M4: a wheeled MuJoCo robot can't drive through a Godot CharacterBody3D.
extends TestCase

# A small four-wheel car driving towards model +x (Godot -z).
const CAR := """
<mujoco>
  <default><geom friction="1.5 0.005 0.0001"/></default>
  <worldbody>
    <geom name="floor" type="plane" size="10 10 0.1"/>
    <body name="chassis" pos="0 0 0.15">
      <freejoint/>
      <geom type="box" size="0.3 0.2 0.05" mass="5"/>
      <body pos="0.2 0.26 -0.05"><joint name="fl" axis="0 1 0"/><geom type="cylinder" size="0.1 0.03" quat="0.7071 -0.7071 0 0" mass="0.5"/></body>
      <body pos="0.2 -0.26 -0.05"><joint name="fr" axis="0 1 0"/><geom type="cylinder" size="0.1 0.03" quat="0.7071 -0.7071 0 0" mass="0.5"/></body>
      <body pos="-0.2 0.26 -0.05"><joint name="rl" axis="0 1 0"/><geom type="cylinder" size="0.1 0.03" quat="0.7071 -0.7071 0 0" mass="0.5"/></body>
      <body pos="-0.2 -0.26 -0.05"><joint name="rr" axis="0 1 0"/><geom type="cylinder" size="0.1 0.03" quat="0.7071 -0.7071 0 0" mass="0.5"/></body>
    </body>
  </worldbody>
  <actuator>
    <velocity name="vfl" joint="fl" kv="20" forcerange="-8 8"/>
    <velocity name="vfr" joint="fr" kv="20" forcerange="-8 8"/>
    <velocity name="vrl" joint="rl" kv="20" forcerange="-8 8"/>
    <velocity name="vrr" joint="rr" kv="20" forcerange="-8 8"/>
  </actuator>
</mujoco>
"""

var world: MujocoWorld
var car: MujocoModel3D
var person: CharacterBody3D
var tick := 0
var min_z := INF
var person_start := Vector3()
var max_speed := 0.0

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	car = MujocoModel3D.new()
	car.name = "Car"
	car.model = MujocoModel.from_string(CAR)
	car.initial_controls = {"vfl": 10.0, "vfr": 10.0, "vrl": 10.0, "vrr": 10.0} # 1 m/s
	add_child(car)
	person = CharacterBody3D.new()
	person.name = "Person"
	var cs := CollisionShape3D.new()
	var cap := CapsuleShape3D.new()
	cap.radius = 0.3
	cap.height = 1.8
	cs.shape = cap
	person.add_child(cs)
	person.position = Vector3(0, 0.9, -2.0)
	add_child(person)
	person_start = person.position

func _physics_process(_d: float) -> void:
	tick += 1
	var z: float = car.body("chassis").global_transform.origin.z
	min_z = minf(min_z, z)
	max_speed = maxf(max_speed, car.body("chassis").linear_velocity.length())
	if tick >= 360:
		# The chassis front is 0.3 ahead of its centre; the person's surface is 0.3 from its axis.
		var front_gap := (min_z - 0.3) - (person_start.z + 0.3)
		# Blocked: the car stops at the person. MuJoCo's soft contact lets 32 N of wheel thrust press a
		# few centimetres into the (infinitely heavy) mirror.
		var stopped: bool = car.body("chassis").linear_velocity.length() < 0.05
		finish(max_speed > 0.5 and stopped and front_gap > -0.05 and person.position == person_start, {
			"closest_chassis_z": min_z, "front_gap": front_gap, "max_speed": max_speed,
			"person_moved": person.position.distance_to(person_start), "final_speed": car.body("chassis").linear_velocity.length()})
