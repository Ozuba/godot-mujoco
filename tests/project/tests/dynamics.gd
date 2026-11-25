# Kinematics, dynamics and equality constraints (DECISIONS.md D59, D60):
#  - Jacobians match finite differences of the tip's motion;
#  - the mass matrix is symmetric positive definite and inverse_dynamics(a) - inverse_dynamics(0) = M a;
#  - a computed-torque controller (MujocoController, inverse_dynamics + set_generalized_forces) makes a
#    double pendulum without actuators track a trajectory;
#  - damped least-squares IK on the Panda's position actuators reaches a target;
#  - an MJCF weld holds a box and lets it go; a world weld between the Panda's hand and a separate box
#    carries the box with the arm.
#   --threaded=0|1
extends TestCase

const PENDULUM := """
<mujoco><option gravity="0 0 -9.81"/><worldbody>
  <body name="l1" pos="0 0 2"><joint name="j1" type="hinge" axis="0 1 0"/>
    <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" mass="1"/>
    <body name="l2" pos="0.5 0 0"><joint name="j2" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0.4 0 0" size="0.03" mass="0.7"/>
    </body>
  </body>
</worldbody></mujoco>
"""
const WELDED := """
<mujoco><worldbody>
  <body name="crate" pos="0 0 1.0"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.5"/></body>
</worldbody>
<equality><weld name="hold" body1="crate" active="false"/></equality></mujoco>
"""
const BOX := """
<mujoco><worldbody>
  <body name="box" pos="0 0 0"><freejoint/><geom type="box" size="0.02 0.02 0.02" mass="0.1" contype="0" conaffinity="0"/></body>
</worldbody></mujoco>
"""

class ComputedTorque extends MujocoController:
	var t := 0.0
	var max_err := 0.0
	func _substep(model: MujocoModel3D, dt: float) -> void:
		t += dt
		var q := model.get_qpos()
		var v := model.get_qvel()
		var qd := PackedFloat64Array([0.6 * sin(2.0 * t), -0.4 + 0.3 * cos(3.0 * t)])
		var vd := PackedFloat64Array([1.2 * cos(2.0 * t), -0.9 * sin(3.0 * t)])
		var ad := PackedFloat64Array([-2.4 * sin(2.0 * t), -2.7 * cos(3.0 * t)])
		var a := PackedFloat64Array([0, 0])
		for i in 2:
			a[i] = ad[i] + 400.0 * (qd[i] - q[i]) + 40.0 * (vd[i] - v[i])
			if t > 0.5:
				max_err = maxf(max_err, absf(qd[i] - q[i]))
		model.set_generalized_forces(model.inverse_dynamics(a))

var world: MujocoWorld
var panda: MujocoModel3D
var pend: MujocoModel3D
var welded: MujocoModel3D
var box: MujocoModel3D
var ctc: ComputedTorque
var tick := 0
var r := {}
var ok := true
var home: PackedFloat64Array
var target := Vector3()
var weld: MujocoEquality
var rel0 := Transform3D()
var rec0 := 0
var crate_y0 := 0.0
const TIP := Vector3(0, 0, 0.1)

func check(name: String, cond: bool, value = null) -> void:
	r[name] = value if value != null else cond
	if not cond:
		ok = false
		r[name + "_FAILED"] = true

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	add_child(floor_body)
	world = MujocoWorld.new()
	world.threaded = arg("threaded", "0") == "1"
	add_child(world)
	panda = MujocoModel3D.new()
	panda.model = load("res://models/menagerie/franka_emika_panda/panda.mjcf")
	panda.keyframe = "home"
	add_child(panda)
	pend = MujocoModel3D.new()
	pend.model = MujocoModel.from_string(PENDULUM)
	pend.position = Vector3(3, 0, 0)
	add_child(pend)
	ctc = ComputedTorque.new()
	ctc.thread_safe = true # touches only its model's handles: may run on the stepping worker
	pend.add_child(ctc)
	welded = MujocoModel3D.new()
	welded.model = MujocoModel.from_string(WELDED)
	welded.position = Vector3(-2, 0, 0)
	add_child(welded)
	box = MujocoModel3D.new()
	box.model = MujocoModel.from_string(BOX)
	box.position = Vector3(0, -5, 0) # placed at the hand before welding
	add_child(box)

func _tip(m: MujocoModel3D) -> Vector3:
	return m.body("hand").global_transform * TIP

func _jacobian_check() -> void:
	var hand := panda.body("hand")
	var p0 := _tip(panda)
	var R0: Basis = hand.global_transform.basis
	var jac := hand.get_jacobian(p0)
	var n: int = jac["columns"]
	var q0 := panda.get_qpos()
	var lin_err := 0.0
	var ang_err := 0.0
	var eps := 1e-4 # transforms are single precision: smaller steps drown in rounding
	for k in 7:
		var q := q0.duplicate()
		q[k] += eps
		panda.set_qpos(q)
		var dp := (_tip(panda) - p0) / eps
		var dR: Basis = hand.global_transform.basis * R0.inverse()
		var w := Vector3(dR[1][2] - dR[2][1], dR[2][0] - dR[0][2], dR[0][1] - dR[1][0]) * 0.5 / eps
		for row in 3:
			lin_err = maxf(lin_err, absf(dp[row] - jac["linear"][row * n + k]))
			ang_err = maxf(ang_err, absf(w[row] - jac["angular"][row * n + k]))
	panda.set_qpos(q0)
	check("jacobian_matches_fd", lin_err < 2e-3 and ang_err < 2e-3, [lin_err, ang_err])

func _matrix_check() -> void:
	var n := panda.get_dof_count()
	var M := panda.get_mass_matrix()
	var sym := 0.0
	for i in n:
		for j in n:
			sym = maxf(sym, absf(M[i * n + j] - M[j * n + i]))
	# Positive definite: Cholesky succeeds.
	var L := PackedFloat64Array()
	L.resize(n * n)
	var pd := true
	for i in n:
		for j in i + 1:
			var s := M[i * n + j]
			for k in j:
				s -= L[i * n + k] * L[j * n + k]
			if i == j:
				pd = pd and s > 0
				L[i * n + i] = sqrt(maxf(s, 1e-30))
			else:
				L[i * n + j] = s / L[j * n + j]
	var a := PackedFloat64Array()
	a.resize(n)
	for i in n:
		a[i] = 0.3 * sin(i + 1.0) if i < 7 else 0.0 # the fingers' equality constraint isn't linear in qacc
	var t0 := panda.inverse_dynamics(PackedFloat64Array(Array(range(n)).map(func(_x): return 0.0)))
	var t1 := panda.inverse_dynamics(a)
	var lin := 0.0
	for i in 7:
		var Ma := 0.0
		for j in n:
			Ma += M[i * n + j] * a[j]
		lin = maxf(lin, absf((t1[i] - t0[i]) - Ma))
	check("mass_matrix_spd", sym < 1e-12 and pd, sym)
	check("inverse_dynamics_linear_in_M", lin < 1e-9, lin)
	check("dof_count", n == 9 and panda.get_bias_forces().size() == 9, n)

func _ik_step() -> void:
	# Damped least squares on the hand tip's position, through the first 7 joints' position servos.
	var jac := panda.body("hand").get_jacobian(_tip(panda))
	var n: int = jac["columns"]
	var e := target - _tip(panda)
	var JJt := Basis()
	for a in 3:
		for b in 3:
			var s := 0.0
			for k in 7:
				s += jac["linear"][a * n + k] * jac["linear"][b * n + k]
			JJt[b][a] = s + (0.01 if a == b else 0.0)
	var y := JJt.inverse() * e
	var q := panda.get_qpos()
	var u := panda.get_ctrl()
	for k in 7:
		var dq := 0.0
		for a in 3:
			dq += jac["linear"][a * n + k] * y[a]
		u[k] = q[k] + clampf(dq, -0.2, 0.2)
	panda.set_ctrl(u)

func _physics_process(_d: float) -> void:
	tick += 1
	match tick:
		5:
			home = panda.get_ctrl()
			_jacobian_check()
			_matrix_check()
			target = _tip(panda) + Vector3(0.12, -0.15, 0.1)
			crate_y0 = welded.body("crate").global_transform.origin.y
			welded.equality("hold").activate() # holds the crate where it is (it fell a little meanwhile)
		120:
			check("mjcf_weld_holds", absf(welded.body("crate").global_transform.origin.y - crate_y0) < 0.002, welded.body("crate").global_transform.origin.y - crate_y0)
			welded.equality("hold").active = false
		180:
			check("mjcf_weld_releases", welded.body("crate").global_transform.origin.y < 0.2, welded.body("crate").global_transform.origin.y)
			check("ik_reaches_target", _tip(panda).distance_to(target) < 0.01, _tip(panda).distance_to(target))
			check("computed_torque_tracks", ctc.max_err < 2e-3, ctc.max_err)
			# Put the box at the hand, then weld them (a world equality: one recompile).
			panda.set_ctrl(home)
			box.body("box").global_transform = panda.body("hand").global_transform * Transform3D(Basis(), Vector3(0, 0, 0.12))
			rec0 = world.get_stats()["recompiles"]
			weld = world.add_weld(panda.body("hand"), box.body("box"))
	if tick > 5 and tick < 180:
		_ik_step()
	if tick > 180 and weld and not r.has("weld_valid"):
		if weld.is_valid():
			r["weld_valid"] = tick
			box.body("box").global_transform = panda.body("hand").global_transform * Transform3D(Basis(), Vector3(0, 0, 0.12))
			box.body("box").linear_velocity = Vector3.ZERO
			weld.activate()
			rel0 = panda.body("hand").global_transform.affine_inverse() * box.body("box").global_transform
	if r.has("weld_valid"):
		var since: int = tick - r["weld_valid"]
		if since > 0 and since < 120:
			var u := home.duplicate()
			u[0] += 0.8 * minf(1.0, since / 60.0) # swing the arm
			panda.set_ctrl(u)
		if since == 120:
			var rel := panda.body("hand").global_transform.affine_inverse() * box.body("box").global_transform
			check("world_weld_carries_box", rel.origin.distance_to(rel0.origin) < 0.01 and absf(panda.get_qpos()[0] - home[0]) > 0.5, rel.origin.distance_to(rel0.origin))
			check("world_weld_one_recompile", int(world.get_stats()["recompiles"]) - rec0 == 1, int(world.get_stats()["recompiles"]) - rec0)
			weld.active = false
		if since == 200:
			check("world_weld_releases", box.body("box").global_transform.origin.y < 0.3, box.body("box").global_transform.origin.y)
			finish(ok, r)
	if tick > 2000:
		check("timeout", false)
		finish(ok, r)
