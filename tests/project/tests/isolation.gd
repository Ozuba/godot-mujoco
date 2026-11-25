# A model that doesn't compile with the world's options (a soft body with flex elasticity under the
# implicit integrator) is left out, and the rest of the world keeps running; changing the world's
# integrator brings it back (DECISIONS.md D57).
extends TestCase

const SOFT := """
<mujoco model="soft">
  <worldbody>
    <flexcomp name="soft" type="grid" count="3 3 3" spacing="0.05 0.05 0.05" pos="0 0 0.5" radius="0.002" dim="3" mass="0.5" dof="trilinear">
      <elasticity young="5e4" poisson="0.2" damping="0.002"/>
      <contact selfcollide="none"/>
    </flexcomp>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var arm: MujocoModel3D
var soft: MujocoModel3D
var tick := 0
var r := {}
var ok := true
var messages: Array[String] = []
var rec0 := 0

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _ready() -> void:
	world = MujocoWorld.new()
	world.integrator = 3 # implicitfast: flex elasticity refuses it in MuJoCo 4
	world.compile_failed.connect(func(msg): messages.append(str(msg)))
	add_child(world)
	arm = MujocoModel3D.new()
	arm.name = "Arm"
	arm.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	arm.keyframe = "home"
	add_child(arm)
	soft = MujocoModel3D.new()
	soft.name = "Soft"
	soft.model = MujocoModel.from_string(SOFT)
	soft.position = Vector3(1, 0, 0)
	add_child(soft)

func _physics_process(_d: float) -> void:
	tick += 1
	if tick == 30:
		var s := world.get_stats()
		check("arm_runs", int(s["instances"]) == 1 and arm.get_qpos().size() == 9 and float(s["sim_time"]) > 0.1, [s["instances"], s["sim_time"]])
		check("soft_left_out", soft.get_qpos().size() == 0)
		check("error_names_soft", messages.size() > 0 and messages[-1].contains("Soft") and messages[-1].contains("integrator"), messages[-1] if messages.size() > 0 else "")
		world.integrator = 0 # Euler: the soft body compiles
		rec0 = world.get_stats()["recompiles"]
	# The recompile runs in the background (headless ticks outrun wall time): wait for it.
	if tick > 30 and (int(world.get_stats()["recompiles"]) > rec0 and not world.get_stats()["compiling"] or tick > 2000):
		var s := world.get_stats()
		check("soft_back_with_euler", int(s["instances"]) == 2 and soft.get_qpos().size() > 0, s["instances"])
		finish(ok, r)
		set_physics_process(false)
