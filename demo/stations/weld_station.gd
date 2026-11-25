# Weld & IK: a Panda finds a crate with damped least-squares inverse kinematics on its Jacobian
# (MujocoBody.get_jacobian), touches it, and the Fingertip attachment's contact_started signal
# (connected in the scene, no code needed to wire it) turns on a MujocoWeld3D. The crate is then
# carried rigidly, without friction or grasping, set down in the tray and let go.
extends Node3D

const TIP := Vector3(0, 0, 0.11) # fingertips, in the hand frame
const PEDESTAL := Vector3(0, 0.12, -0.5) # centre of the pedestal block (0.24 high)
const TRAY := Vector3(0.42, 0.0, -0.22)

@onready var panda: MujocoModel3D = $Panda
@onready var crate: MujocoModel3D = $Crate
@onready var weld: MujocoWeld3D = $Weld

var phase := "wait"
var phase_tick := 0
var home_ctrl: PackedFloat64Array
var home_basis: Basis
var home_tip: Vector3
var target := Vector3()
var welds := 0 ## crates picked up by the weld
var delivered := 0 ## crates that ended up in the tray

func _ready() -> void:
	_block(PEDESTAL, Vector3(0.1, 0.24, 0.1), Color(0.3, 0.32, 0.36))
	# A tray: a floor and four low walls.
	_block(TRAY + Vector3(0, 0.01, 0), Vector3(0.26, 0.02, 0.26), Color(0.25, 0.5, 0.35))
	for s in [Vector3(1, 0, 0), Vector3(-1, 0, 0), Vector3(0, 0, 1), Vector3(0, 0, -1)]:
		var size := Vector3(0.02, 0.06, 0.26) if s.x != 0 else Vector3(0.26, 0.06, 0.02)
		_block(TRAY + s * 0.12 + Vector3(0, 0.03, 0), size, Color(0.25, 0.5, 0.35))

func _block(center: Vector3, size: Vector3, color: Color) -> void:
	var b := StaticBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	cs.shape.size = size
	b.add_child(cs)
	var mi := MeshInstance3D.new()
	mi.mesh = BoxMesh.new()
	mi.mesh.size = size
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	mi.material_override = mat
	b.add_child(mi)
	b.position = center
	add_child(b)

func _tip() -> Vector3:
	return panda.body("hand").global_transform * TIP

func _crate_pos() -> Vector3:
	return crate.body("crate").global_transform.origin

func _go(p: String) -> void:
	phase = p
	phase_tick = 0

func _physics_process(_delta: float) -> void:
	phase_tick += 1
	if phase == "wait":
		if panda.body("hand").is_valid() and phase_tick > 30:
			home_ctrl = panda.get_ctrl()
			home_basis = panda.body("hand").global_transform.basis.orthonormalized()
			home_tip = _tip()
			_go("reach")
		return
	match phase:
		"reach":
			target = _crate_pos() + Vector3(0, 0.15, 0)
			if phase_tick > 60 and _tip().distance_to(target) < 0.01:
				_go("descend")
		"descend":
			# Lower slowly until the fingertip touches the crate (see _on_fingertip_contact).
			target = _crate_pos() + Vector3(0, 0.15 - 0.002 * phase_tick, 0)
			if phase_tick > 120:
				_go("home") # missed: try again
		"lift":
			target = to_global(PEDESTAL) + Vector3(0, 0.45, 0)
			if phase_tick > 70:
				_go("carry")
		"carry":
			target = to_global(TRAY) + Vector3(0, 0.22, 0)
			if phase_tick > 90 and _tip().distance_to(target) < 0.015:
				weld.active = false # let go: the crate falls into the tray
				_go("drop")
		"drop":
			target = to_global(TRAY) + Vector3(0, 0.3, 0)
			if phase_tick == 60:
				var local := to_local(_crate_pos()) - TRAY
				if absf(local.x) < 0.12 and absf(local.z) < 0.12 and local.y < 0.1:
					delivered += 1
				_go("home")
		"home":
			target = home_tip
			if phase_tick == 90:
				crate.reset() # back on the pedestal
			if phase_tick > 120:
				_go("reach")
	_ik_step()

# Called by the Fingertip attachment's contact_started signal (connected in showcase scene).
func _on_fingertip_contact(other: Object) -> void:
	if phase == "descend" and other is MujocoBody and (other as MujocoBody).instance == crate:
		weld.active = true # holds the crate at its current pose relative to the hand
		welds += 1
		_go("lift")

# Damped least squares on the fingertip's position and the hand's orientation (kept as at home,
# fingers down), through the arm's seven position servos.
func _ik_step() -> void:
	var hand := panda.body("hand")
	var tip := _tip()
	var jac := hand.get_jacobian(tip)
	var n: int = jac["columns"]
	var lin: PackedFloat64Array = jac["linear"]
	var ang: PackedFloat64Array = jac["angular"]
	var R := hand.global_transform.basis.orthonormalized()
	var ep := (target - tip).limit_length(0.05)
	var er := 0.5 * (R.x.cross(home_basis.x) + R.y.cross(home_basis.y) + R.z.cross(home_basis.z))
	var e := [ep.x, ep.y, ep.z, er.x, er.y, er.z]
	var J := [] # 6 x 7
	for row in 6:
		var r := []
		for k in 7:
			r.append(lin[row * n + k] if row < 3 else ang[(row - 3) * n + k])
		J.append(r)
	# (J J^T + lambda I) y = e, then dq = J^T y.
	var A := []
	for a in 6:
		var r := []
		for b in 6:
			var s := 0.0
			for k in 7:
				s += J[a][k] * J[b][k]
			r.append(s + (0.002 if a == b else 0.0))
		A.append(r)
	var y := _solve(A, e)
	var q := panda.get_qpos()
	var u := home_ctrl.duplicate()
	for k in 7:
		var dq := 0.0
		for a in 6:
			dq += J[a][k] * y[a]
		u[k] = q[k] + clampf(dq, -0.08, 0.08)
	u[7] = 0.0 # gripper closed: the fingertips touch the crate's top
	panda.set_ctrl(u)

# Gaussian elimination with partial pivoting (6 x 6).
func _solve(A: Array, b: Array) -> Array:
	var n := b.size()
	var M := []
	for i in n:
		var r: Array = A[i].duplicate()
		r.append(b[i])
		M.append(r)
	for c in n:
		var p := c
		for i in range(c + 1, n):
			if absf(M[i][c]) > absf(M[p][c]):
				p = i
		var tmp = M[c]
		M[c] = M[p]
		M[p] = tmp
		for i in range(c + 1, n):
			var f: float = M[i][c] / M[c][c]
			for j in range(c, n + 1):
				M[i][j] -= f * M[c][j]
	var x := []
	x.resize(n)
	for i in range(n - 1, -1, -1):
		var s: float = M[i][n]
		for j in range(i + 1, n):
			s -= M[i][j] * x[j]
		x[i] = s / M[i][i]
	return x
