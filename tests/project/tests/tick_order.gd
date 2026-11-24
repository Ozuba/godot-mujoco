# SPEC §7.1: MuJoCo steps before Godot's physics server in the same tick. Run with
# physics/3d/run_on_separate_thread off and on (the runner writes override.cfg).
#
# Every tick logs "M" when MuJoCo has stepped (MujocoWorld.stepped) and "G" when Godot's physics
# server integrates a body (_integrate_forces, on the physics thread when it's separate). Each G
# must come after the M of the same tick and must already see that tick's MuJoCo time.
extends TestCase

const TICKS := 300

class Probe extends RigidBody3D:
	var owner_test
	func _integrate_forces(_state: PhysicsDirectBodyState3D) -> void:
		owner_test.log_event("G", Engine.get_physics_frames())

var world: MujocoWorld
var log_mutex := Mutex.new()
var events: Array = []

const XML := """
<mujoco><worldbody><body><joint type="hinge" axis="0 1 0"/>
<geom type="capsule" fromto="0 0 0 0 0 -1" size="0.02"/></body></worldbody></mujoco>
"""

func log_event(kind: String, frame: int) -> void:
	log_mutex.lock()
	events.append([kind, frame, world.get_sim_time()])
	log_mutex.unlock()

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	world.stepped.connect(func(_t): log_event("M", Engine.get_physics_frames()))
	var inst := MujocoModel3D.new()
	inst.model = MujocoModel.from_string(XML)
	inst.initial_joint_positions = {}
	add_child(inst)
	var probe := Probe.new()
	probe.owner_test = self
	probe.custom_integrator = true
	probe.can_sleep = false
	probe.gravity_scale = 0.0
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	probe.add_child(cs)
	probe.position = Vector3(10, 0, 0)
	add_child(probe)

func _physics_process(_delta: float) -> void:
	log_mutex.lock()
	var n := events.size()
	log_mutex.unlock()
	if n < TICKS * 2 + 20:
		return
	log_mutex.lock()
	var ev := events.duplicate()
	log_mutex.unlock()
	var threaded: bool = ProjectSettings.get_setting("physics/3d/run_on_separate_thread")
	# Skip until the first M (the server may integrate once before MuJoCo's first tick).
	var start := 0
	while start < ev.size() and ev[start][0] != "M":
		start += 1
	var violations := 0
	var stale := 0
	var pairs := 0
	var last_m_time := -1.0
	var expect := "M"
	for i in range(start, ev.size()):
		var e = ev[i]
		if e[0] != expect:
			violations += 1
		if e[0] == "M":
			last_m_time = e[2]
			expect = "G"
		else:
			pairs += 1
			if e[2] != last_m_time:
				stale += 1
			expect = "M"
	finish(violations == 0 and stale == 0 and pairs >= TICKS,
		{"separate_thread": threaded, "ticks_checked": pairs, "order_violations": violations, "stale_reads": stale})
