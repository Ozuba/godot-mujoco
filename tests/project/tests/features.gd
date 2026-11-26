# Planes and height fields of models in Godot physics, mocap bodies, tendon handles, exact ray
# queries, deforming visuals with flex proxies, and debug draw of meshes, height fields and joint
# limits (DECISIONS.md D66-D71).
#   --case=floor|mocap|tendon|ray|visuals|debug|frames|cloth  [--threaded=0|1]
extends TestCase

# A model floor (plane) at the instance's height, and a raised plateau (height field).
const PLANE := """
<mujoco><worldbody><geom name="floor" type="plane" size="1 1 0.1"/></worldbody></mujoco>
"""
const HFIELD := """
<mujoco>
  <asset><hfield name="hf" nrow="4" ncol="4" size="0.6 0.6 0.3 0.1"
    elevation="0 0 0 0  0 1 1 0  0 1 1 0  0 0 0 0"/></asset>
  <worldbody><geom name="terrain" type="hfield" hfield="hf"/></worldbody>
</mujoco>
"""
const MOCAP := """
<mujoco><worldbody>
  <body name="target" mocap="true" pos="0 0 1"><geom name="pad" type="box" size="0.1 0.1 0.1"/></body>
</worldbody></mujoco>
"""
const TENDON := """
<mujoco>
  <worldbody>
    <site name="a" pos="0 0 1"/>
    <body name="slider" pos="0 0 0.5">
      <joint name="s" type="slide" axis="0 0 1" damping="5"/>
      <geom type="sphere" size="0.03" mass="1" contype="0" conaffinity="0"/><site name="b"/>
    </body>
  </worldbody>
  <tendon><spatial name="t" limited="true" range="0.3 0.6" width="0.005"><site site="a"/><site site="b"/></spatial></tendon>
  <actuator><motor name="m" tendon="t" gear="2"/></actuator>
</mujoco>
"""
const RAY := """
<mujoco><worldbody>
  <geom name="floor" type="plane" size="2 2 0.1"/>
  <body name="box" pos="0 0 0.1"><freejoint/><geom name="boxgeom" type="box" size="0.1 0.1 0.1"/></body>
  <geom name="hidden" type="box" size="0.1 0.1 0.1" pos="0 -1 0.5" rgba="1 1 1 0"/>
</worldbody></mujoco>
"""
const CLOTH := """
<mujoco><worldbody>
  <flexcomp name="cloth" type="grid" count="9 9 1" spacing="0.05 0.05 0.05" pos="0 0 0.6" radius="0.005" dim="2" mass="0.2" rgba="0.2 0.6 1 1">
    <edge equality="true"/><contact selfcollide="none"/>
  </flexcomp>
</worldbody></mujoco>
"""
const DEFORM := """
<mujoco>
  <asset><hfield name="hf" nrow="3" ncol="3" size="0.2 0.2 0.1 0.05" elevation="0 0 0 0 1 0 0 0 0"/></asset>
  <worldbody>
    <geom type="hfield" hfield="hf" pos="0 1 0" contype="0" conaffinity="0"/>
    <site name="a" pos="0 0 1.5"/>
    <body name="bob" pos="0 0 1"><freejoint/><geom type="sphere" size="0.05" contype="0" conaffinity="0"/><site name="b"/></body>
  </worldbody>
  <tendon><spatial name="rope" limited="true" range="0 0.5" width="0.01" rgba="1 0.5 0 1"><site site="a"/><site site="b"/></spatial></tendon>
  <deformable>
    <skin name="sk" rgba="0.9 0.2 0.2 1" vertex="-0.1 -0.1 1  0.1 -0.1 1  0 0.1 1  0 0 1.1" face="0 2 1  0 1 3  1 2 3  2 0 3">
      <bone body="bob" bindpos="0 0 1" bindquat="1 0 0 0" vertid="0 1 2 3" vertweight="1 1 1 1"/>
    </skin>
  </deformable>
</mujoco>
"""
const DEBUG_MESH := """
<mujoco>
  <asset><mesh name="tet" vertex="0 0 0  0.1 0 0  0 0.1 0  0 0 0.1"/></asset>
  <worldbody><geom type="mesh" mesh="tet"/></worldbody>
</mujoco>
"""
const DEBUG_HFIELD := """
<mujoco>
  <asset><hfield name="hf" nrow="3" ncol="3" size="0.2 0.2 0.1 0.05" elevation="0 0 0 0 1 0 0 0 0"/></asset>
  <worldbody><geom type="hfield" hfield="hf"/></worldbody>
</mujoco>
"""
const DEBUG_LIMITS := """
<mujoco><worldbody>
  <body name="link" pos="0 0 1"><joint name="hinge" type="hinge" axis="0 1 0" range="-90 90"/>
    <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" contype="0" conaffinity="0"/></body>
  <body name="cart" pos="1 0 1"><joint name="rail" type="slide" axis="1 0 0" range="-0.2 0.3"/>
    <geom type="box" size="0.05 0.05 0.05" contype="0" conaffinity="0"/></body>
</worldbody></mujoco>
"""

const SLAB := """
<mujoco><worldbody><geom name="slab" type="box" size="0.2 0.2 0.05"/></worldbody></mujoco>
"""
const ROBOT := """
<mujoco><worldbody><body name="b" pos="0 0 0.5"><geom type="sphere" size="0.05"/></body></worldbody></mujoco>
"""

const DEBUG_FLEX := """
<mujoco><worldbody>
  <flexcomp name="patch" type="grid" count="3 3 1" spacing="0.1 0.1 0.1" pos="0 0 1" radius="0.01" dim="2" mass="0.1">
    <edge equality="true"/><pin id="0 1 2 3 4 5 6 7 8"/>
  </flexcomp>
  <flexcomp name="free" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" pos="1 0 1" radius="0.01" dim="2" mass="0.1">
    <edge equality="true"/>
  </flexcomp>
</worldbody></mujoco>
"""

const HAMMOCK := """
<mujoco><worldbody>
  <flexcomp name="net" type="grid" count="9 9 1" spacing="0.09 0.09 0.09" pos="0 0 0.7" radius="0.01" dim="2" mass="0.3">
    <edge equality="true" solref="0.015 0.5"/><contact selfcollide="none" condim="3"/><pin id="0 8 72 80"/>
  </flexcomp>
</worldbody></mujoco>
"""

var world: MujocoWorld
var tick := 0
var r := {}
var nodes := {}

func _instance(xml: String, pos: Vector3, nm: String) -> MujocoModel3D:
	var i := MujocoModel3D.new()
	i.name = nm
	i.model = MujocoModel.from_string(xml)
	i.position = pos
	add_child(i)
	nodes[nm] = i
	return i

func _ball(pos: Vector3, radius := 0.05) -> RigidBody3D:
	var b := RigidBody3D.new()
	b.mass = 0.2
	var cs := CollisionShape3D.new()
	cs.shape = SphereShape3D.new()
	cs.shape.radius = radius
	b.add_child(cs)
	b.position = pos
	add_child(b)
	return b

func _static_box(pos: Vector3, size: Vector3) -> StaticBody3D:
	var s := StaticBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	cs.shape.size = size
	s.add_child(cs)
	s.position = pos
	add_child(s)
	return s

func _godot_ray(from: Vector3, to: Vector3, exclude := []) -> Dictionary:
	var q := PhysicsRayQueryParameters3D.create(from, to)
	q.exclude = exclude
	return get_viewport().find_world_3d().direct_space_state.intersect_ray(q)

func _ready() -> void:
	world = MujocoWorld.new()
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	r["engine"] = ProjectSettings.get_setting("physics/3d/physics_engine")
	match arg("case"):
		"floor":
			_instance(PLANE, Vector3(0, 0.5, 0), "plane")
			_instance(HFIELD, Vector3(3, 1.0, 0), "hfield")
			nodes["ball_plane"] = _ball(Vector3(0, 1.5, 0))
			nodes["ball_hfield"] = _ball(Vector3(3, 2.0, 0))
		"mocap":
			_instance(MOCAP, Vector3.ZERO, "mocap")
		"tendon":
			_instance(TENDON, Vector3.ZERO, "tendon")
		"ray":
			_instance(RAY, Vector3.ZERO, "ray")
			nodes["static"] = _static_box(Vector3(2, 0.25, 0), Vector3(0.5, 0.5, 0.5))
		"visuals":
			var floor_body := StaticBody3D.new()
			var fs := CollisionShape3D.new()
			fs.shape = WorldBoundaryShape3D.new()
			floor_body.add_child(fs)
			add_child(floor_body)
			nodes["floor"] = floor_body
			world.integrator = 0 # as in flex_probe
			_instance(CLOTH, Vector3.ZERO, "cloth")
			_instance(DEFORM, Vector3(2, 0, 0), "deform")
		"frames":
			# Geom poses written at runtime must reach MuJoCo (D72): adopted spares of a rotated cube and
			# a rotated 0.1 x 0.2 x 0.3 box, and a model's static geom (at its body's frame) after the
			# instance moves.
			_instance(ROBOT, Vector3(0, 0, -3), "robot").interaction_radius = 0.5
			_instance(SLAB, Vector3(3, 0, 0), "slab")
			for spec in [["cube", Vector3(0.1, 0.1, 0.1), Vector3(-1, 1, 0)], ["brick", Vector3(0.1, 0.2, 0.3), Vector3(1, 1, 0)]]:
				var b := RigidBody3D.new()
				b.name = spec[0]
				b.gravity_scale = 0.0
				var cs := CollisionShape3D.new()
				cs.shape = BoxShape3D.new()
				cs.shape.size = spec[1]
				b.add_child(cs)
				b.transform = Transform3D(Basis(Vector3(1, 2, 3).normalized(), 0.7), spec[2])
				add_child(b)
				nodes[spec[0]] = b
		"cloth":
			# Godot balls caught by a cloth: coupled near the flex, so MuJoCo resolves the contact with the
			# ball's mass (D74). Without coupling both engines saw the other's object as immovable.
			var fl := StaticBody3D.new()
			var fsh := CollisionShape3D.new()
			fsh.shape = WorldBoundaryShape3D.new()
			fl.add_child(fsh)
			add_child(fl)
			_instance(HAMMOCK, Vector3.ZERO, "hammock_a")
			_instance(HAMMOCK, Vector3(3, 0, 0), "hammock_b")
			nodes["dropped"] = _ball(Vector3(0.05, 1.5, 0.0), 0.09)
			var start := Vector3(1.8, 1.8, 0.03)
			var thrown := _ball(start, 0.09)
			thrown.linear_velocity = (Vector3(3, 0.75, 0) - start).normalized() * 6.0
			nodes["thrown"] = thrown
		"debug":
			_instance(DEBUG_MESH, Vector3(0, 0, 0), "debug_mesh")
		_:
			finish(false, {"error": "unknown case"})

func _debug_vertices() -> int:
	for c in world.get_children(true):
		if c is MeshInstance3D and c.mesh is ImmediateMesh:
			return c.mesh.surface_get_arrays(0)[Mesh.ARRAY_VERTEX].size() if c.mesh.get_surface_count() > 0 else 0
	return -1

# Internal MeshInstance3D visuals of an instance, with their world AABBs.
func _visual_nodes(inst: Node) -> Array:
	var out := []
	for c in inst.get_children(true):
		if c.name == "_MujocoVisuals":
			for v in c.get_children():
				if v is MeshInstance3D and v.mesh != null:
					out.append(v)
	return out

func _physics_process(_d: float) -> void:
	tick += 1
	match arg("case"):
		"floor": _floor()
		"mocap": _mocap()
		"tendon": _tendon()
		"ray": _ray()
		"visuals": _visuals()
		"debug": _debug()
		"frames": _frames()
		"cloth": _cloth()

func _floor() -> void:
	if tick < 150:
		return
	var yp: float = nodes["ball_plane"].global_position.y
	var yh: float = nodes["ball_hfield"].global_position.y
	var hit := _godot_ray(Vector3(3, 3, 0), Vector3(3, -3, 0), [nodes["ball_hfield"].get_rid()])
	r["ball_on_plane"] = yp # plane at 0.5, radius 0.05; Godot Physics allows 0.01 penetration
	r["ball_on_hfield"] = yh # plateau at 1.0 + 0.3, radius 0.05; on any Godot trimesh, Jolt rests 0.02 low
	r["ray_hfield_y"] = hit.get("position", Vector3(0, -9, 0)).y
	r["ray_collider"] = str(hit.get("collider"))
	finish(absf(yp - 0.55) < 0.015 and absf(yh - 1.35) < 0.025 and absf(r["ray_hfield_y"] - 1.3) < 0.005 and hit.get("collider") == nodes["hfield"], r)

func _mocap() -> void:
	var inst: MujocoModel3D = nodes["mocap"]
	var target := inst.body("target")
	var goal := Transform3D(Basis(Vector3.UP, 0.5), Vector3(1, 2, 0.5))
	if tick == 10:
		r["is_mocap"] = target.mocap
		target.global_transform = goal
		r["pose_right_after_write"] = target.global_transform.origin.distance_to(goal.origin)
	if tick == 20:
		r["pose_after_ticks"] = target.global_transform.origin.distance_to(goal.origin)
		r["rotation_error"] = target.global_transform.basis.get_rotation_quaternion().angle_to(goal.basis.get_rotation_quaternion())
		var hit := _godot_ray(Vector3(1, 3, 0.5), Vector3(1, -3, 0.5))
		r["proxy_top"] = hit.get("position", Vector3(0, -9, 0)).y # box half size 0.1 above 2.0
		set_meta("recompiles", world.get_stats()["recompiles"])
		_static_box(Vector3(-3, 0, 0), Vector3(1, 0.2, 1)) # shared static geometry changed: recompile
	if tick > 20 and tick < 200 and int(world.get_stats()["recompiles"]) > int(get_meta("recompiles")) and not r.has("pose_after_recompile"):
		r["pose_after_recompile"] = target.global_transform.origin.distance_to(goal.origin)
		r["recompiled"] = true
	if tick == 200 or r.has("pose_after_recompile"):
		finish(r.get("is_mocap", false) and r.get("pose_right_after_write", 1) < 1e-4 and r.get("pose_after_ticks", 1) < 1e-4 and r.get("rotation_error", 1) < 1e-4 and
			absf(r.get("proxy_top", 0) - 2.1) < 0.005 and r.get("pose_after_recompile", 1) < 1e-4, r)

func _tendon() -> void:
	var inst: MujocoModel3D = nodes["tendon"]
	var t := inst.tendon("t")
	if tick == 100:
		inst.actuator("m").control = 1.0
	if tick < 160:
		return
	var a := inst.site("a").global_transform.origin
	var b := inst.site("b").global_transform.origin
	r["length"] = t.length
	r["site_distance"] = a.distance_to(b)
	r["velocity"] = t.velocity
	r["limited"] = t.limited
	r["limits"] = t.limits
	r["actuator_force"] = t.actuator_force # motor force 1 x gear 2
	r["limit_force"] = t.limit_force
	r["path_points"] = t.get_path().size()
	r["actuator_force_handle"] = inst.actuator("m").force
	finish(absf(r["length"] - r["site_distance"]) < 1e-6 and absf(r["length"] - 0.6) < 0.005 and absf(r["velocity"]) < 1e-3 and r["limited"] and
		r["limits"].is_equal_approx(Vector2(0.3, 0.6)) and absf(r["actuator_force"] - 2.0) < 1e-9 and absf(r["limit_force"]) > 1.0 and r["path_points"] == 2, r)

func _ray() -> void:
	if tick < 60:
		return
	var box := (nodes["ray"] as MujocoModel3D).body("box")
	var top := world.cast_ray(Vector3(0, 3, 0), Vector3(0, -1, 0))
	var past_box := world.cast_ray(Vector3(0, 3, 0), Vector3(0, -1, 0), true, box)
	var no_static := world.cast_ray(Vector3(0, 3, 0), Vector3(0, -1, 0), false, box)
	var short := world.cast_ray(Vector3(0, 3, 0), Vector3(0, 1, 0))
	var godot_static := world.cast_ray(Vector3(2, 3, 0), Vector3(2, -1, 0))
	# The transparent box (rgba alpha 0) at model (0, -1, 0.5) is Godot (1, 0.5, 0): MuJoCo rays skip it.
	var hidden := world.cast_ray(Vector3(1, 3, 0), Vector3(1, 0.3, 0))
	r["top_y"] = top.get("position", Vector3(0, -9, 0)).y
	r["top_body"] = top["body"].name if top.get("body") else ""
	r["top_geom"] = top["geom"].name if top.get("geom") else ""
	r["top_normal"] = top.get("normal", Vector3())
	r["top_distance"] = top.get("distance", -1.0)
	r["past_box_y"] = past_box.get("position", Vector3(0, -9, 0)).y
	r["past_box_geom"] = past_box["geom"].name if past_box.get("geom") else ""
	r["past_box_body_null"] = past_box.get("body") == null
	r["no_static_empty"] = no_static.is_empty()
	r["short_empty"] = short.is_empty()
	r["godot_static_collider"] = godot_static.get("collider") == nodes["static"]
	r["godot_static_y"] = godot_static.get("position", Vector3(0, -9, 0)).y
	r["hidden_skipped"] = hidden.is_empty()
	finish(absf(r["top_y"] - 0.2) < 0.002 and r["top_body"] == "box" and r["top_geom"] == "boxgeom" and r["top_normal"].is_equal_approx(Vector3.UP) and
		absf(r["top_distance"] - 2.8) < 0.002 and absf(r["past_box_y"]) < 1e-4 and r["past_box_geom"] == "floor" and r["past_box_body_null"] and
		r["no_static_empty"] and r["short_empty"] and r["godot_static_collider"] and absf(r["godot_static_y"] - 0.5) < 0.002 and r["hidden_skipped"], r)

func _visuals() -> void:
	var cloth: MujocoModel3D = nodes["cloth"]
	var deform: MujocoModel3D = nodes["deform"]
	if tick == 5:
		r["cloth_visual_nodes"] = _visual_nodes(cloth).size()
		r["deform_visual_nodes"] = _visual_nodes(deform).size() # hfield + sphere + tendon + skin
		set_meta("cloth_y0", _visual_nodes(cloth)[0].get_aabb().get_center().y if r["cloth_visual_nodes"] > 0 else NAN)
	if tick < 180:
		return
	var cn := _visual_nodes(cloth)
	var cloth_box: AABB = cn[0].get_aabb() if cn.size() > 0 else AABB()
	r["cloth_start_y"] = get_meta("cloth_y0")
	r["cloth_end_y"] = cloth_box.get_center().y
	r["cloth_flat"] = cloth_box.size.y < 0.02
	# Godot sees the cloth: a ray hits it, reporting its instance, at its height above the floor.
	var hit := _godot_ray(Vector3(0, 2, 0), Vector3(0, -1, 0))
	r["ray_hits_cloth"] = hit.get("collider") == cloth
	r["ray_cloth_y"] = hit.get("position", Vector3(0, -9, 0)).y
	# The bob hangs from the rope; the skin follows it and the tendon spans the rope.
	var bob := deform.body("bob").global_transform.origin
	var skin_ok := false
	var tendon_ok := false
	var hfield_ok := false
	var a := deform.site("a").global_transform.origin
	for v in _visual_nodes(deform):
		var box: AABB = v.get_aabb()
		if v.mesh is ArrayMesh and v.top_level and v.global_transform == Transform3D():
			if box.get_center().distance_to(bob + Vector3(0, 0.05, 0)) < 0.06 and box.size.x > 0.15:
				skin_ok = true # skin: 0.2 wide, around the bob (vertices up to 0.1 above it)
			if box.has_point(a.lerp(bob, 0.5)) and box.size.y > 0.4:
				tendon_ok = true
		elif v.mesh is ArrayMesh and v.mesh.surface_get_array_len(0) == 9:
			hfield_ok = true # 3 x 3 grid vertices
	r["bob_y"] = bob.y
	r["skin_follows_bob"] = skin_ok
	r["tendon_drawn"] = tendon_ok
	r["hfield_drawn"] = hfield_ok
	r["proxies"] = world.get_stats()["proxies"]
	finish(r["cloth_visual_nodes"] == 1 and r["deform_visual_nodes"] == 4 and r["cloth_end_y"] < r["cloth_start_y"] - 0.3 and r["cloth_flat"] and
		r["ray_hits_cloth"] and r["ray_cloth_y"] > 0.0 and r["ray_cloth_y"] < 0.03 and skin_ok and tendon_ok and hfield_ok, r)

# Largest distance between MuJoCo's surface (rays in geom group 5, the spares, or all groups) and
# the faces of a box of half extents h at transform t.
func _face_error(t: Transform3D, h: Vector3, groups: int) -> float:
	var worst := 0.0
	for k in 3:
		for sgn in [-1.0, 1.0]:
			var n: Vector3 = t.basis[k].normalized() * sgn
			var hit := world.cast_ray(t.origin + n * 1.0, t.origin, true, null, groups)
			var off: float = (hit["position"] - t.origin).dot(n) - h[k] if not hit.is_empty() else 1.0
			worst = maxf(worst, absf(off))
	return worst

func _frames() -> void:
	if tick == 5:
		r["adopted"] = [world.adopt(nodes["cube"]), world.adopt(nodes["brick"])]
		(nodes["slab"] as Node3D).position = Vector3(3, 1, 0.5) # welded instance moved: its static geom follows
	if tick < 30:
		return
	r["cube_face_error"] = _face_error(nodes["cube"].global_transform, Vector3(0.05, 0.05, 0.05), 32)
	r["brick_face_error"] = _face_error(nodes["brick"].global_transform, Vector3(0.05, 0.1, 0.15), 32)
	var top := world.cast_ray(Vector3(3, 3, 0.5), Vector3(3, -3, 0.5))
	r["moved_slab_top"] = top.get("position", Vector3(0, -9, 0)).y # 1.0 + 0.05
	finish(r["adopted"] == [true, true] and r["cube_face_error"] < 1e-4 and r["brick_face_error"] < 1e-4 and absf(r["moved_slab_top"] - 1.05) < 1e-4, r)

func _cloth() -> void:
	if tick < 150:
		return
	r["dropped_y"] = nodes["dropped"].global_position.y # rests in the cloth (0.7 minus the sag), not on the floor
	r["thrown_y"] = nodes["thrown"].global_position.y
	r["couplings"] = world.get_stats()["couplings"]
	finish(r["dropped_y"] > 0.5 and r["thrown_y"] > 0.5 and r["couplings"] >= 2, r)

func _debug() -> void:
	# One drawing per step: a tetrahedron mesh (6 hull edges, its bounding box would be 12), a 3 x 3
	# height field (6 row and 6 column segments), joint limits (hinge: axis, 2 limit spokes, 12 arc
	# segments, current spoke; slide: axis, travel, 2 end ticks, current tick), and flexes as their
	# edges (3x3: 12 sides + 4 diagonals; 2x2: 4 + 1) without their vertex bodies' joints and frames
	# (D73). Each step swaps the instance and waits for the recompile (it runs in the background).
	var steps := [
		["debug_mesh", DEBUG_MESH, MujocoWorld.DEBUG_COLLISION_GEOMS, "mesh_lines"],
		["debug_hfield", DEBUG_HFIELD, MujocoWorld.DEBUG_COLLISION_GEOMS, "hfield_lines"],
		["debug_limits", DEBUG_LIMITS, MujocoWorld.DEBUG_JOINT_AXES, "limit_lines"],
		["debug_flex", DEBUG_FLEX, MujocoWorld.DEBUG_COLLISION_GEOMS | MujocoWorld.DEBUG_JOINT_AXES | MujocoWorld.DEBUG_BODY_FRAMES, "flex_lines"],
	]
	var step: int = get_meta("debug_step", 0)
	if tick == 1:
		world.debug_draw = steps[0][2]
		world.compiled.connect(func(): set_meta("debug_compiles", int(get_meta("debug_compiles", 0)) + 1))
		set_meta("debug_target", 0)
		set_meta("debug_wait", 0)
	# Measure a few ticks after the step's world compiled (the first step: any compile so far).
	var compiles: int = get_meta("debug_compiles", 0) + (1 if tick > 1 and step == 0 and world.get_stats()["instances"] > 0 else 0)
	if step < steps.size() and compiles > int(get_meta("debug_target", 0)):
		set_meta("debug_wait", int(get_meta("debug_wait", 0)) + 1)
		if int(get_meta("debug_wait")) < 3:
			return
		r[steps[step][3]] = _debug_vertices() / 2
		step += 1
		set_meta("debug_step", step)
		set_meta("debug_wait", 0)
		if step < steps.size():
			nodes[steps[step - 1][0]].queue_free()
			_instance(steps[step][1], Vector3.ZERO, steps[step][0])
			world.debug_draw = steps[step][2]
			set_meta("debug_target", int(get_meta("debug_compiles", 0))) # wait for the next compile
	if step >= steps.size() or tick > 600:
		finish(r.get("mesh_lines") == 6 and r.get("hfield_lines") == 12 and r.get("limit_lines") == 16 + 5 and r.get("flex_lines") == 16 + 5, r)
