# Handles and instance API (SPEC §5.2, §5.4, §6.5): contacts, sensors, accelerations, controls,
# teleport, reset, state kept across a runtime recompile, invalid handles after removal.
extends TestCase

const XML := """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="box" pos="0 0 1">
      <freejoint name="free"/>
      <geom name="boxgeom" type="box" size="0.1 0.1 0.1" mass="1"/>
      <site name="imu"/>
    </body>
    <body name="pend" pos="2 0 2">
      <joint name="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -1" size="0.02" mass="1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator><motor name="m" joint="hinge" ctrlrange="-5 5"/></actuator>
  <sensor><jointpos name="hp" joint="hinge"/><accelerometer name="acc" site="imu"/></sensor>
</mujoco>
"""

var world: MujocoWorld
var inst: MujocoModel3D
var other: MujocoModel3D
var other_handle: MujocoBody
var tick := 0
var r := {}
var ok := true
var hinge_before := 0.0

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	inst = MujocoModel3D.new()
	inst.name = "Rig"
	inst.model = MujocoModel.from_string(XML)
	add_child(inst)

func _physics_process(_d: float) -> void:
	tick += 1
	var g: float = ProjectSettings.get_setting("physics/3d/default_gravity")
	if tick == 90:
		var box := inst.body("box")
		check("box_rest_height", absf(box.global_transform.origin.y - 0.1) < 2e-3, box.global_transform.origin.y)
		var fy := 0.0
		var normals_up := true
		var contacts := box.get_contacts()
		for c in contacts:
			fy += c["force"].y
			normals_up = normals_up and c["normal"].y > 0.99
		check("contacts", contacts.size() >= 1 and normals_up, contacts.size())
		check("contact_force_balances_weight", absf(fy - g) < 0.05 * g, fy)
		check("accelerometer_at_rest", absf(inst.sensor("acc").value.size() - 3) == 0 and absf(Vector3(inst.sensor("acc").value[0], inst.sensor("acc").value[1], inst.sensor("acc").value[2]).length() - g) < 0.05, inst.sensor("acc").value)
		check("body_acceleration_world", box.get_acceleration().distance_to(Vector3(0, g, 0)) < 0.05, box.get_acceleration())
		check("jointpos_sensor", absf(inst.sensor("hp").value[0] - inst.joint("hinge").position) < 1e-12)
		check("full_name", inst.get_full_name("box") == "api/Rig/box" or inst.get_full_name("box").ends_with("Rig/box"), inst.get_full_name("box"))
		check("qpos_size", inst.get_qpos().size() == 8, inst.get_qpos().size())
		check("free_joint_position_is_transform", inst.joint("free").position is Transform3D)
		inst.actuator("m").control = 5.0
	if tick == 92:
		check("actuator_force", absf(inst.actuator("m").force - 5.0) < 1e-12, inst.actuator("m").force)
		check("joint_force", absf(inst.joint("hinge").force - 5.0) < 1e-12, inst.joint("hinge").force)
		inst.actuator("m").control = 0.0
		inst.teleport(Transform3D(Basis(), Vector3(3, 0, 0)))
		check("teleport_free_body", inst.body("box").global_transform.origin.distance_to(Vector3(3, 0.1, 0)) < 3e-3, inst.body("box").global_transform.origin)
		check("teleport_zero_velocity", inst.body("box").linear_velocity.length() < 1e-9)
		check("teleport_welded_body", absf(inst.body("pend").global_transform.origin.x - 3.0) < 1e-5, inst.body("pend").global_transform.origin)
	if tick == 100:
		inst.reset()
		check("reset_hinge", absf(inst.joint("hinge").position) < 1e-12)
		check("reset_box_at_instance", inst.body("box").global_transform.origin.distance_to(Vector3(3, 1, 0)) < 1e-5, inst.body("box").global_transform.origin)
		inst.actuator("m").control = 2.0
	if tick == 110:
		# Adding an instance at runtime recompiles; existing state is kept (SPEC §6.5).
		hinge_before = inst.joint("hinge").position
		other = MujocoModel3D.new()
		other.name = "Other"
		other.model = inst.model
		other.position = Vector3(-3, 0, 0)
		add_child(other)
		other_handle = other.body("box")
	if tick == 111:
		# The new instance's handle compiles it synchronously (SPEC §6.5): it is usable at once.
		check("new_instance_handle_valid", other_handle.is_valid())
		var s := world.get_stats()
		check("state_kept_across_recompile", absf(inst.joint("hinge").position - hinge_before) > 0 and absf(inst.joint("hinge").position - hinge_before) < 0.05, inst.joint("hinge").position - hinge_before)
		check("recompiled", int(s["recompiles"]) >= 2, s["recompiles"])
		other.queue_free()
	if tick == 113:
		check("handle_invalid_after_removal", not other_handle.is_valid())
		check("old_handle_still_valid", inst.body("box").is_valid())
		finish(ok, r)
