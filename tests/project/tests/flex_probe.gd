# Deformables through the integration: cloth (2D flex) drapes on a table, a soft cube (3D flex,
# trilinear) rests on a Godot floor, a cable (1D flex) hangs from its pinned end, and a spatial
# tendon holds a weight, all at the positions standalone MuJoCo gives (DECISIONS.md D50).
extends TestCase

const CLOTH := """
<mujoco model="cloth">
  <worldbody>
    <geom name="table" type="box" size="0.15 0.15 0.05" pos="0 0 0.3"/>
    <flexcomp name="cloth" type="grid" count="9 9 1" spacing="0.05 0.05 0.05" pos="0 0 0.6" radius="0.005" dim="2" mass="0.2">
      <edge equality="true"/>
      <contact selfcollide="none"/>
    </flexcomp>
  </worldbody>
</mujoco>
"""
const SOFT := """
<mujoco model="soft">
  <worldbody>
    <flexcomp name="soft" type="grid" count="4 4 4" spacing="0.05 0.05 0.05" pos="0 0 0.5" radius="0.002" dim="3" mass="0.5" dof="trilinear">
      <elasticity young="5e4" poisson="0.2" damping="0.002"/>
      <contact selfcollide="none"/>
    </flexcomp>
  </worldbody>
</mujoco>
"""
const CABLE := """
<mujoco model="cable">
  <worldbody>
    <flexcomp name="cable" type="grid" count="20 1 1" spacing="0.03 0.03 0.03" pos="0.3 0 0.8" radius="0.006" dim="1" mass="0.1">
      <edge equality="true" damping="0.01"/>
      <pin id="0"/>
    </flexcomp>
  </worldbody>
</mujoco>
"""
const TENDON := """
<mujoco model="tendon">
  <worldbody>
    <site name="anchor" pos="0 0 1"/>
    <body name="weight" pos="0 0 0.6"><freejoint/><geom type="sphere" size="0.04" mass="0.5"/><site name="hook"/></body>
  </worldbody>
  <tendon><spatial name="rope" limited="true" range="0 0.4" width="0.004"><site site="anchor"/><site site="hook"/></spatial></tendon>
</mujoco>
"""

var world: MujocoWorld
var inst := {}
var errors := {}
var tick := 0

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.integrator = int(arg("integrator", "0")) # flex elasticity needs Euler or discrete in MuJoCo 4
	add_child(world)
	world.compile_failed.connect(func(msg): errors["world"] = str(msg))
	var x := 0.0
	for k in ["cloth", "soft", "cable", "tendon"]:
		var m := MujocoModel.from_string({"cloth": CLOTH, "soft": SOFT, "cable": CABLE, "tendon": TENDON}[k])
		var i := MujocoModel3D.new()
		i.name = k
		i.model = m
		i.position = Vector3(x, 0, 0)
		x += 1.0
		add_child(i)
		inst[k] = i

func _visuals(n: Node) -> int:
	var c := 0
	for ch in n.get_children(true):
		if ch.name == "_MujocoVisuals":
			c += ch.get_child_count()
	return c

func _physics_process(_d: float) -> void:
	tick += 1
	if tick == 3:
		for k in inst:
			var b0 = inst[k].body("cloth_40" if k == "cloth" else ("soft_1_1_1" if k == "soft" else ("cable_19" if k == "cable" else "weight")))
			set_meta(k + "_start", b0.global_transform.origin.y if b0.is_valid() else NAN)
	if tick == 5 and arg("save") != "":
		world.save_mjcf(arg("save"))
	if tick < 240:
		return
	var r := {"errors": errors, "stats": {"instances": world.get_stats()["instances"], "contacts": world.get_stats()["contacts"], "last_error": world.get_stats()["last_error"]}}
	for k in inst:
		var name: String = "cloth_40" if k == "cloth" else ("soft_1_1_1" if k == "soft" else ("cable_19" if k == "cable" else "weight"))
		var b = inst[k].body(name)
		r[k] = {"probe_body_valid": b.is_valid(), "start_y": get_meta(k + "_start", NAN), "end_y": b.global_transform.origin.y if b.is_valid() else NAN,
			"visual_nodes": _visuals(inst[k]), "nq": inst[k].get_qpos().size()}
	# Standalone MuJoCo 4.0.1 (z up, same models, plane floor): cloth centre 0.355, cable tip 0.246,
	# soft cube top 0.151, weight 0.600 (tendon length 0.4 from the anchor at 1.0).
	var expect := {"cloth": 0.355, "cable": 0.246, "soft": 0.151, "tendon": 0.5996}
	var ok: bool = errors.is_empty() and int(r["stats"]["instances"]) == 4
	for k in expect:
		ok = ok and absf(r[k]["end_y"] - expect[k]) < 0.01
	finish(ok, r)
