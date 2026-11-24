# M2 features without a dedicated acceptance test: models built in code (SPEC §5.6), runtime
# overrides and override properties (§5.2, §6.5), MANUAL stepping (§7.7), pause and space gravity
# (§5.5), options_source, contact signals (§5.4).
extends TestCase

const PENDULUM := """
<mujoco>
  <worldbody>
    <body name="pole" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom name="rod" type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"""

const DROP := """
<mujoco>
  <option timestep="0.005"/>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="box" pos="0 0 0.5"><freejoint/><geom type="box" size="0.05 0.05 0.05"/></body>
  </worldbody>
</mujoco>
"""

var world: MujocoWorld
var from_xml: MujocoModel3D
var from_code: MujocoModel3D
var damped: MujocoModel3D
var dropper: MujocoModel3D
var tick := 0
var r := {}
var ok := true
var rec_before := 0
var max_code_diff := 0.0
var contact_events: Array[String] = []
var sim_at_pause := 0.0
var manual_world: MujocoWorld
var manual_inst: MujocoModel3D

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _code_model() -> MujocoModel:
	# The same pendulum as PENDULUM, built through the spec bindings.
	var m := MujocoModel.new()
	var pole := m.get_world_body().add_body("pole")
	pole.pos = Vector3(0, 0, 1)
	var j := pole.add_joint("hinge")
	j.type = 3 # mjJNT_HINGE
	j.axis = Vector3(0, 1, 0)
	var g := pole.add_geom("rod")
	g.type = 3 # mjGEOM_CAPSULE
	g.fromto = PackedFloat64Array([0, 0, 0, 0, 0, -0.5])
	# Exact values go through PackedFloat64Array; Vector3 is single precision.
	g.size = PackedFloat64Array([0.02, 0, 0])
	g.contype = 0
	g.conaffinity = 0
	return m

func _add(name: String, model: MujocoModel, pos: Vector3, ijp := {}) -> MujocoModel3D:
	var i := MujocoModel3D.new()
	i.name = name
	i.model = model
	i.position = pos
	i.initial_joint_positions = ijp
	add_child(i)
	return i

func _ready() -> void:
	process_mode = Node.PROCESS_MODE_ALWAYS # keeps running while the tree is paused
	world = MujocoWorld.new()
	world.process_mode = Node.PROCESS_MODE_PAUSABLE # this test node is ALWAYS; the world must pause
	add_child(world)
	from_xml = _add("FromXml", MujocoModel.from_string(PENDULUM), Vector3(0, 0, 0), {"hinge": 0.5})
	var cm := _code_model()
	from_code = _add("FromCode", cm, Vector3(2, 0, 0), {"hinge": 0.5})
	damped = _add("Damped", MujocoModel.from_string(PENDULUM), Vector3(4, 0, 0), {"hinge": 0.5})
	dropper = _add("Dropper", MujocoModel.from_string(DROP), Vector3(0, 0, 4))
	var box := dropper.body("box")
	box.contact_monitor = true
	box.contact_started.connect(func(other): contact_events.append("started:" + (other.name if other else "null")))
	check("code_model_validates", cm.validate() == "", cm.validate())
	check("code_model_mjcf_roundtrip", MujocoModel.from_string(cm.mjcf).validate() == "")
	check("spec_element_read", is_equal_approx(cm.find_body("pole").pos.z, 1.0))
	var vm := _code_model()
	vm.find_geom("rod").size = Vector3(0.02, 0, 0)
	check("vector3_precision", absf(vm.find_geom("rod").get_field("size")[0] - 0.02) < 1e-6)
	check("override_property_listed", damped.get_property_list().any(func(p): return p.name == "joint/hinge/damping"))
	check("override_property_default", is_equal_approx(damped.get("joint/hinge/damping"), 0.0), damped.get("joint/hinge/damping"))
	check("same_handle_object", damped.joint("hinge") == damped.joint("hinge"))
	# A world in its own World3D, stepped manually; its model's <option> is the options source.
	var vp := SubViewport.new()
	vp.own_world_3d = true
	add_child(vp)
	manual_world = MujocoWorld.new()
	manual_world.step_mode = MujocoWorld.STEP_MODE_MANUAL
	vp.add_child(manual_world)
	manual_inst = MujocoModel3D.new()
	manual_inst.name = "ManualDrop"
	manual_inst.model = MujocoModel.from_string(DROP)
	vp.add_child(manual_inst)
	manual_world.options_source = manual_world.get_path_to(manual_inst)

func _physics_process(_d: float) -> void:
	tick += 1
	var a: float = from_xml.joint("hinge").position
	var b: float = from_code.joint("hinge").position
	max_code_diff = maxf(max_code_diff, absf(a - b))
	if tick == 30:
		rec_before = world.get_stats()["recompiles"]
		damped.set("joint/hinge/damping", 2.0)
		check("override_value", damped.get("joint/hinge/damping") == 2.0)
		check("override_stored", damped.overrides.get("joint/hinge/damping") == 2.0)
	if tick == 150:
		check("code_model_matches_xml", max_code_diff == 0.0, max_code_diff)
		check("runtime_override_no_recompile", int(world.get_stats()["recompiles"]) == rec_before, int(world.get_stats()["recompiles"]) - rec_before)
		var amp_free: float = absf(from_xml.joint("hinge").velocity) + absf(from_xml.joint("hinge").position)
		var amp_damped: float = absf(damped.joint("hinge").velocity) + absf(damped.joint("hinge").position)
		check("runtime_override_takes_effect", amp_damped < 0.5 * amp_free, [amp_damped, amp_free])
		check("contact_signal", contact_events.size() >= 1 and contact_events[0] == "started:world", contact_events)
		check("manual_world_not_stepped_by_ticks", manual_world.get_sim_time() == 0.0, manual_world.get_sim_time())
		manual_world.step(10)
		check("manual_step", is_equal_approx(manual_world.get_sim_time(), 0.05), manual_world.get_sim_time())
		check("options_source_timestep", is_equal_approx(manual_world.get_stats()["timestep"], 0.005), manual_world.get_stats()["timestep"])
		check("main_world_ignores_model_option", is_equal_approx(world.get_stats()["timestep"], 0.002))
		# Gravity follows the physics space.
		PhysicsServer3D.area_set_param(get_world_3d().space, PhysicsServer3D.AREA_PARAM_GRAVITY, 3.0)
	if tick == 152:
		check("space_gravity_followed", is_equal_approx(world.get_stats()["gravity"].length(), 3.0), world.get_stats()["gravity"])
		PhysicsServer3D.area_set_param(get_world_3d().space, PhysicsServer3D.AREA_PARAM_GRAVITY, 9.8)
		sim_at_pause = world.get_sim_time()
		get_tree().paused = true
	if tick == 162:
		check("paused_tree_stops_world", world.get_sim_time() == sim_at_pause, world.get_sim_time() - sim_at_pause)
		get_tree().paused = false
		damped.set("joint/hinge/range", Vector2(-0.1, 0.1))
	if tick == 163:
		# pose/ at runtime reads and writes the live joint position.
		check("pose_property_live", absf(from_xml.get("pose/hinge") - from_xml.joint("hinge").position) < 1e-12)
		from_xml.set("pose/hinge", 0.1)
		check("pose_property_write", absf(from_xml.joint("hinge").position - 0.1) < 1e-12, from_xml.joint("hinge").position)
	if tick == 164:
		finish(ok, r)
