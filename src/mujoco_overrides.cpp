#include "mujoco_overrides.h"

#include <godot_cpp/core/math.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "mj_util.h"
#include "mjs_fields.gen.h"
#include "mujoco_spec.h"

namespace godot_mujoco {

bool parse_override_key(const String &p_key, OverrideKey &r_key) {
	PackedStringArray parts = p_key.split("/");
	if (parts.size() < 3) {
		return false;
	}
	r_key.kind = parts[0];
	r_key.attr = parts[parts.size() - 1];
	// Element names may themselves contain '/' (e.g. prefixed names).
	PackedStringArray mid;
	for (int i = 1; i < parts.size() - 1; i++) {
		mid.push_back(parts[i]);
	}
	r_key.name = String("/").join(mid);
	r_key.type = (mjtObj)mju_str2Type(r_key.kind.utf8().get_data());
	return r_key.type != mjOBJ_UNKNOWN && !r_key.name.is_empty() && !r_key.attr.is_empty();
}

// ---------------------------------------------------------------------------------------------
// Compile time

// MJCF attribute names that differ from mjs field names.
static String field_alias(mjtObj type, const String &attr) {
	if (type == mjOBJ_JOINT) {
		if (attr == "solreflimit") {
			return "solref_limit";
		}
		if (attr == "solimplimit") {
			return "solimp_limit";
		}
		if (attr == "solreffriction") {
			return "solref_friction";
		}
		if (attr == "solimpfriction") {
			return "solimp_friction";
		}
	}
	if (type == mjOBJ_BODY && attr == "diaginertia") {
		return "inertia";
	}
	if (type == mjOBJ_TENDON) {
		if (attr == "solreflimit") {
			return "solref_limit";
		}
		if (attr == "solimplimit") {
			return "solimp_limit";
		}
	}
	return attr;
}

bool apply_overrides_to_spec(mjSpec *p_spec, const Dictionary &p_overrides, PackedStringArray &r_warnings) {
	bool structural = false;
	Array keys = p_overrides.keys();
	for (int i = 0; i < keys.size(); i++) {
		String key = keys[i];
		Variant value = p_overrides[key];
		OverrideKey k;
		if (!parse_override_key(key, k)) {
			r_warnings.push_back(vformat("override '%s': expected \"<kind>/<name>/<attribute>\" with a MuJoCo element kind.", key));
			continue;
		}
		mjsElement *e = mjs_findElement(p_spec, k.type, k.name.utf8().get_data());
		if (!e) {
			r_warnings.push_back(vformat("override '%s': the model has no %s named '%s'.", key, k.kind, k.name));
			continue;
		}
		if (!find_runtime_attr(k.type, k.attr)) {
			structural = true;
		}
		// Actuator gain shortcuts (position/velocity semantics, as in MJCF).
		if (k.type == mjOBJ_ACTUATOR && (k.attr == "kp" || k.attr == "kv")) {
			mjsActuator *a = mjs_asActuator(e);
			double v = value;
			if (k.attr == "kp") {
				a->gainprm[0] = v;
				a->biasprm[1] = -v;
			} else {
				a->biasprm[2] = -v;
				if (a->biasprm[1] == 0) {
					a->gainprm[0] = v; // velocity actuator
				}
			}
			continue;
		}
		const GMField *f = gm_find_field(k.type, field_alias(k.type, k.attr));
		if (!f) {
			r_warnings.push_back(vformat("override '%s': %s has no attribute '%s'.", key, k.kind, k.attr));
			continue;
		}
		String err;
		if (!gm_field_set(gm_struct_of(e), *f, value, err)) {
			r_warnings.push_back(vformat("override '%s': %s", key, err));
		}
	}
	return structural;
}

// ---------------------------------------------------------------------------------------------
// Runtime table

static Variant vec(const mjtNum *v, int n) {
	switch (n) {
		case 1:
			return v[0];
		case 2:
			return Vector2(v[0], v[1]);
		case 3:
			return Vector3(v[0], v[1], v[2]);
		default: {
			PackedFloat64Array a;
			a.resize(n);
			for (int i = 0; i < n; i++) {
				a.set(i, v[i]);
			}
			return a;
		}
	}
}

static String put(mjtNum *dst, int n, const Variant &v, bool quat = false) {
	std::vector<double> d;
	if (!gm_variant_to_doubles(v, d, quat) || (int)d.size() != n) {
		return vformat("expects %d number%s", n, n == 1 ? "" : "s");
	}
	for (int i = 0; i < n; i++) {
		dst[i] = d[i];
	}
	return String();
}

static Variant color(const float *c) {
	return Color(c[0], c[1], c[2], c[3]);
}

static String put_color(float *dst, const Variant &v) {
	std::vector<double> d;
	if (!gm_variant_to_doubles(v, d, false) || d.size() != 4) {
		return "expects a Color";
	}
	for (int i = 0; i < 4; i++) {
		dst[i] = (float)d[i];
	}
	return String();
}

static int joint_dofs(const mjModel *m, int j) {
	switch (m->jnt_type[j]) {
		case mjJNT_FREE:
			return 6;
		case mjJNT_BALL:
			return 3;
		default:
			return 1;
	}
}

// Bounding sphere and box of a primitive geom after a size change.
void update_geom_bounds(mjModel *m, int g) {
	const mjtNum *s = m->geom_size + 3 * g;
	mjtNum *aabb = m->geom_aabb + 6 * g;
	mjtNum r = m->geom_rbound[g];
	switch (m->geom_type[g]) {
		case mjGEOM_SPHERE:
			r = s[0];
			aabb[3] = aabb[4] = aabb[5] = s[0];
			break;
		case mjGEOM_CAPSULE:
			r = s[0] + s[1];
			aabb[3] = aabb[4] = s[0];
			aabb[5] = s[0] + s[1];
			break;
		case mjGEOM_CYLINDER:
			r = mju_sqrt(s[0] * s[0] + s[1] * s[1]);
			aabb[3] = aabb[4] = s[0];
			aabb[5] = s[1];
			break;
		case mjGEOM_ELLIPSOID:
			r = mju_max(s[0], mju_max(s[1], s[2]));
			aabb[3] = s[0];
			aabb[4] = s[1];
			aabb[5] = s[2];
			break;
		case mjGEOM_BOX:
			r = mju_sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
			aabb[3] = s[0];
			aabb[4] = s[1];
			aabb[5] = s[2];
			break;
		default:
			break;
	}
	aabb[0] = aabb[1] = aabb[2] = 0;
	m->geom_rbound[g] = r;
}

void refresh_body_collision(mjModel *m, int body) {
	if (body < 0 || body >= m->nbody) {
		return;
	}
	int contype = 0, conaffinity = 0;
	mjtNum margin = 0;
	int g0 = m->body_geomadr[body], gn = m->body_geomnum[body];
	// Each geom's bounding box in the body's inertial frame, which is the frame MuJoCo's BVH uses
	// (it equals the body frame only when the inertia isn't offset or rotated).
	std::vector<mjtNum> boxes(6 * MAX(gn, 1), 0);
	mjtNum lo[3] = { mjMAXVAL, mjMAXVAL, mjMAXVAL }, hi[3] = { -mjMAXVAL, -mjMAXVAL, -mjMAXVAL };
	mjtNum Ri[9];
	mju_quat2Mat(Ri, m->body_iquat + 4 * body);
	for (int k = 0; k < gn; k++) {
		int g = g0 + k;
		contype |= m->geom_contype[g];
		conaffinity |= m->geom_conaffinity[g];
		margin = mju_max(margin, m->geom_margin[g] + m->geom_gap[g]);
		mjtNum Rg[9], R[9], c[3], rel[3], pos[3];
		mju_quat2Mat(Rg, m->geom_quat + 4 * g);
		mju_mulMatTMat(R, Ri, Rg, 3, 3, 3); // geom frame -> inertial frame
		mju_sub3(rel, m->geom_pos + 3 * g, m->body_ipos + 3 * body);
		mju_mulMatTVec3(pos, Ri, rel);
		mju_mulMatVec3(c, R, m->geom_aabb + 6 * g);
		for (int i = 0; i < 3; i++) {
			mjtNum h = 0;
			for (int j = 0; j < 3; j++) {
				h += mju_abs(R[3 * i + j]) * m->geom_aabb[6 * g + 3 + j];
			}
			boxes[6 * k + i] = pos[i] + c[i];
			boxes[6 * k + 3 + i] = h;
			lo[i] = mju_min(lo[i], boxes[6 * k + i] - h);
			hi[i] = mju_max(hi[i], boxes[6 * k + i] + h);
		}
	}
	m->body_contype[body] = contype;
	m->body_conaffinity[body] = conaffinity;
	m->body_margin[body] = margin;
	if (gn == 0) {
		return;
	}
	// Leaves get their geom's box; inner nodes the union of the body's geoms (conservative).
	for (int n = m->body_bvhadr[body]; n >= 0 && n < m->body_bvhadr[body] + m->body_bvhnum[body]; n++) {
		int g = m->bvh_nodeid[n];
		mjtNum *box = m->bvh_aabb + 6 * n;
		if (g >= g0 && g < g0 + gn) {
			mju_copy(box, boxes.data() + 6 * (g - g0), 6);
		} else {
			for (int i = 0; i < 3; i++) {
				box[i] = 0.5 * (lo[i] + hi[i]);
				box[3 + i] = 0.5 * (hi[i] - lo[i]);
			}
		}
	}
}

#define GET(body) [](const mjModel *m, int id) -> Variant { return body; }
#define SET(body) [](mjModel *m, int id, const Variant &v) -> String { body }

static std::vector<RuntimeAttr> make_table() {
	std::vector<RuntimeAttr> t = {
		// joints
		{ mjOBJ_JOINT, "joint", "damping", Variant::FLOAT, GET(m->dof_damping[m->jnt_dofadr[id]]),
				SET(double x = v; for (int k = 0; k < joint_dofs(m, id); k++) { m->dof_damping[m->jnt_dofadr[id] + k] = x; } return String();), false },
		{ mjOBJ_JOINT, "joint", "armature", Variant::FLOAT, GET(m->dof_armature[m->jnt_dofadr[id]]),
				SET(double x = v; for (int k = 0; k < joint_dofs(m, id); k++) { m->dof_armature[m->jnt_dofadr[id] + k] = x; } return String();), true },
		{ mjOBJ_JOINT, "joint", "frictionloss", Variant::FLOAT, GET(m->dof_frictionloss[m->jnt_dofadr[id]]),
				SET(double x = v; for (int k = 0; k < joint_dofs(m, id); k++) { m->dof_frictionloss[m->jnt_dofadr[id] + k] = x; } return String();), false },
		{ mjOBJ_JOINT, "joint", "stiffness", Variant::FLOAT, GET(m->jnt_stiffness[id]), SET(return put(m->jnt_stiffness + id, 1, v);), false },
		{ mjOBJ_JOINT, "joint", "range", Variant::VECTOR2, GET(vec(m->jnt_range + 2 * id, 2)), SET(return put(m->jnt_range + 2 * id, 2, v);), false },
		{ mjOBJ_JOINT, "joint", "springref", Variant::FLOAT, GET(m->qpos_spring[m->jnt_qposadr[id]]),
				SET(if (m->jnt_type[id] != mjJNT_HINGE && m->jnt_type[id] != mjJNT_SLIDE) { return String("only for hinge and slide joints"); } return put(m->qpos_spring + m->jnt_qposadr[id], 1, v);), false },
		{ mjOBJ_JOINT, "joint", "margin", Variant::FLOAT, GET(m->jnt_margin[id]), SET(return put(m->jnt_margin + id, 1, v);), false },
		{ mjOBJ_JOINT, "joint", "solreflimit", Variant::VECTOR2, GET(vec(m->jnt_solref + mjNREF * id, mjNREF)), SET(return put(m->jnt_solref + mjNREF * id, mjNREF, v);), false },
		{ mjOBJ_JOINT, "joint", "solimplimit", Variant::PACKED_FLOAT64_ARRAY, GET(vec(m->jnt_solimp + mjNIMP * id, mjNIMP)), SET(return put(m->jnt_solimp + mjNIMP * id, mjNIMP, v);), false },
		// geoms
		{ mjOBJ_GEOM, "geom", "friction", Variant::VECTOR3, GET(vec(m->geom_friction + 3 * id, 3)), SET(return put(m->geom_friction + 3 * id, 3, v);), false },
		{ mjOBJ_GEOM, "geom", "rgba", Variant::COLOR, GET(color(m->geom_rgba + 4 * id)), SET(return put_color(m->geom_rgba + 4 * id, v);), false },
		{ mjOBJ_GEOM, "geom", "solref", Variant::VECTOR2, GET(vec(m->geom_solref + mjNREF * id, mjNREF)), SET(return put(m->geom_solref + mjNREF * id, mjNREF, v);), false },
		{ mjOBJ_GEOM, "geom", "solimp", Variant::PACKED_FLOAT64_ARRAY, GET(vec(m->geom_solimp + mjNIMP * id, mjNIMP)), SET(return put(m->geom_solimp + mjNIMP * id, mjNIMP, v);), false },
		{ mjOBJ_GEOM, "geom", "solmix", Variant::FLOAT, GET(m->geom_solmix[id]), SET(return put(m->geom_solmix + id, 1, v);), false },
		{ mjOBJ_GEOM, "geom", "margin", Variant::FLOAT, GET(m->geom_margin[id]), SET(String e = put(m->geom_margin + id, 1, v); refresh_body_collision(m, m->geom_bodyid[id]); return e;), false },
		{ mjOBJ_GEOM, "geom", "gap", Variant::FLOAT, GET(m->geom_gap[id]), SET(String e = put(m->geom_gap + id, 1, v); refresh_body_collision(m, m->geom_bodyid[id]); return e;), false },
		{ mjOBJ_GEOM, "geom", "condim", Variant::INT, GET(m->geom_condim[id]),
				SET(int c = v; if (c != 1 && c != 3 && c != 4 && c != 6) { return String("condim must be 1, 3, 4 or 6"); } m->geom_condim[id] = c; return String();), false },
		{ mjOBJ_GEOM, "geom", "contype", Variant::INT, GET(m->geom_contype[id]), SET(m->geom_contype[id] = (int)v; refresh_body_collision(m, m->geom_bodyid[id]); return String();), false },
		{ mjOBJ_GEOM, "geom", "conaffinity", Variant::INT, GET(m->geom_conaffinity[id]), SET(m->geom_conaffinity[id] = (int)v; refresh_body_collision(m, m->geom_bodyid[id]); return String();), false },
		{ mjOBJ_GEOM, "geom", "priority", Variant::INT, GET(m->geom_priority[id]), SET(m->geom_priority[id] = (int)v; return String();), false },
		{ mjOBJ_GEOM, "geom", "size", Variant::VECTOR3, GET(vec(m->geom_size + 3 * id, 3)),
				SET(int ty = m->geom_type[id]; if (ty == mjGEOM_MESH || ty == mjGEOM_HFIELD || ty == mjGEOM_SDF) { return String("only for primitive geoms"); }
						String e = put(m->geom_size + 3 * id, 3, v); if (e.is_empty()) { update_geom_bounds(m, id); refresh_body_collision(m, m->geom_bodyid[id]); } return e;),
				false },
		// bodies
		{ mjOBJ_BODY, "body", "mass", Variant::FLOAT, GET(m->body_mass[id]), SET(return put(m->body_mass + id, 1, v);), true },
		{ mjOBJ_BODY, "body", "diaginertia", Variant::VECTOR3, GET(vec(m->body_inertia + 3 * id, 3)), SET(return put(m->body_inertia + 3 * id, 3, v);), true },
		{ mjOBJ_BODY, "body", "gravcomp", Variant::FLOAT, GET(m->body_gravcomp[id]), SET(return put(m->body_gravcomp + id, 1, v);), false },
		{ mjOBJ_BODY, "body", "pos", Variant::VECTOR3, GET(vec(m->body_pos + 3 * id, 3)), SET(return put(m->body_pos + 3 * id, 3, v);), false },
		{ mjOBJ_BODY, "body", "quat", Variant::QUATERNION, GET(quat_from_mj(m->body_quat + 4 * id)),
				SET(String e = put(m->body_quat + 4 * id, 4, v, true); mju_normalize4(m->body_quat + 4 * id); return e;), false },
		// actuators
		{ mjOBJ_ACTUATOR, "actuator", "ctrlrange", Variant::VECTOR2, GET(vec(m->actuator_ctrlrange + 2 * id, 2)), SET(return put(m->actuator_ctrlrange + 2 * id, 2, v);), false },
		{ mjOBJ_ACTUATOR, "actuator", "forcerange", Variant::VECTOR2, GET(vec(m->actuator_forcerange + 2 * id, 2)), SET(return put(m->actuator_forcerange + 2 * id, 2, v);), false },
		{ mjOBJ_ACTUATOR, "actuator", "gainprm", Variant::PACKED_FLOAT64_ARRAY, GET(vec(m->actuator_gainprm + mjNGAIN * id, mjNGAIN)), SET(return put(m->actuator_gainprm + mjNGAIN * id, mjNGAIN, v);), false },
		{ mjOBJ_ACTUATOR, "actuator", "biasprm", Variant::PACKED_FLOAT64_ARRAY, GET(vec(m->actuator_biasprm + mjNBIAS * id, mjNBIAS)), SET(return put(m->actuator_biasprm + mjNBIAS * id, mjNBIAS, v);), false },
		{ mjOBJ_ACTUATOR, "actuator", "kp", Variant::FLOAT, GET(m->actuator_gainprm[mjNGAIN * id]),
				SET(double x = v; m->actuator_gainprm[mjNGAIN * id] = x; m->actuator_biasprm[mjNBIAS * id + 1] = -x; return String();), false },
		{ mjOBJ_ACTUATOR, "actuator", "kv", Variant::FLOAT, GET(-m->actuator_biasprm[mjNBIAS * id + 2]),
				SET(double x = v; m->actuator_biasprm[mjNBIAS * id + 2] = -x; if (m->actuator_biasprm[mjNBIAS * id + 1] == 0) { m->actuator_gainprm[mjNGAIN * id] = x; } return String();), false },
		// sites
		{ mjOBJ_SITE, "site", "pos", Variant::VECTOR3, GET(vec(m->site_pos + 3 * id, 3)), SET(m->site_sameframe[id] = mjSAMEFRAME_NONE; return put(m->site_pos + 3 * id, 3, v);), false },
		{ mjOBJ_SITE, "site", "quat", Variant::QUATERNION, GET(quat_from_mj(m->site_quat + 4 * id)),
				SET(m->site_sameframe[id] = mjSAMEFRAME_NONE; String e = put(m->site_quat + 4 * id, 4, v, true); mju_normalize4(m->site_quat + 4 * id); return e;), false },
		{ mjOBJ_SITE, "site", "size", Variant::VECTOR3, GET(vec(m->site_size + 3 * id, 3)), SET(return put(m->site_size + 3 * id, 3, v);), false },
		{ mjOBJ_SITE, "site", "rgba", Variant::COLOR, GET(color(m->site_rgba + 4 * id)), SET(return put_color(m->site_rgba + 4 * id, v);), false },
		// tendons
		{ mjOBJ_TENDON, "tendon", "stiffness", Variant::FLOAT, GET(m->tendon_stiffness[id]), SET(return put(m->tendon_stiffness + id, 1, v);), false },
		{ mjOBJ_TENDON, "tendon", "damping", Variant::FLOAT, GET(m->tendon_damping[id]), SET(return put(m->tendon_damping + id, 1, v);), false },
		{ mjOBJ_TENDON, "tendon", "frictionloss", Variant::FLOAT, GET(m->tendon_frictionloss[id]), SET(return put(m->tendon_frictionloss + id, 1, v);), false },
		{ mjOBJ_TENDON, "tendon", "range", Variant::VECTOR2, GET(vec(m->tendon_range + 2 * id, 2)), SET(return put(m->tendon_range + 2 * id, 2, v);), false },
		{ mjOBJ_TENDON, "tendon", "margin", Variant::FLOAT, GET(m->tendon_margin[id]), SET(return put(m->tendon_margin + id, 1, v);), false },
	};
	return t;
}

const std::vector<RuntimeAttr> &runtime_attrs() {
	static std::vector<RuntimeAttr> table = make_table();
	return table;
}

const RuntimeAttr *find_runtime_attr(mjtObj p_type, const String &p_attr) {
	CharString a = p_attr.utf8();
	for (const RuntimeAttr &r : runtime_attrs()) {
		if (r.type == p_type && strcmp(r.attr, a.get_data()) == 0) {
			return &r;
		}
	}
	return nullptr;
}

void refresh_model_constants(mjModel *m, mjData *d) {
	// mj_setConst works at qpos0 using its mjData as scratch; keep the simulation's data intact.
	mjData *tmp = mj_makeData(m);
	mj_setConst(m, tmp);
	mj_deleteData(tmp);
	if (d) {
		mj_forward(m, d);
	}
}

} // namespace godot_mujoco

namespace godot_mujoco {

void set_free_body_mass(mjModel *m, int body, int dof, double mass, const mjtNum inertia[3], const mjtNum ipos[3], const mjtNum iquat[4]) {
	double old_mass = m->body_mass[body];
	m->body_mass[body] = mass;
	mju_copy3(m->body_inertia + 3 * body, inertia);
	mju_copy3(m->body_ipos + 3 * body, ipos);
	mju_copy4(m->body_iquat + 4 * body, iquat);
	// MuJoCo takes xipos / ximat from the body frame when they coincided at compile time.
	bool same = ipos[0] == 0 && ipos[1] == 0 && ipos[2] == 0 && iquat[0] == 1 && iquat[1] == 0 && iquat[2] == 0 && iquat[3] == 0;
	m->body_sameframe[body] = same ? mjSAMEFRAME_BODY : mjSAMEFRAME_NONE;
	m->body_subtreemass[body] = mass; // spares have no children
	m->body_subtreemass[0] += mass - old_mass;
	// dof_M0: the mass-matrix diagonal of the free joint (linear in world, angular in the body
	// frame): m, m, m and the diagonal of the inertia about the body origin.
	mjtNum R[9], D[9] = { 0 }, tmp[9], Io[9];
	mju_quat2Mat(R, iquat);
	for (int i = 0; i < 3; i++) {
		D[4 * i] = inertia[i];
	}
	mju_mulMatMat(tmp, R, D, 3, 3, 3);
	mju_mulMatMatT(Io, tmp, R, 3, 3, 3);
	double cc = mju_dot3(ipos, ipos);
	for (int i = 0; i < 3; i++) {
		m->dof_M0[dof + i] = mass;
		m->dof_M0[dof + 3 + i] = Io[4 * i] + mass * (cc - ipos[i] * ipos[i]);
	}
	double mean_inertia = (inertia[0] + inertia[1] + inertia[2]) / 3.0;
	m->body_invweight0[2 * body] = 1.0 / mass;
	m->body_invweight0[2 * body + 1] = mean_inertia > 0 ? 1.0 / mean_inertia : 0;
	for (int k = 0; k < 6; k++) {
		m->dof_invweight0[dof + k] = k < 3 ? 1.0 / mass : m->body_invweight0[2 * body + 1];
	}
}


} // namespace godot_mujoco

namespace godot_mujoco {

static const double BOUNCE_TIMECONST = 0.02; // MuJoCo's default contact time constant

// Rebound height ratio (restitution squared) of MuJoCo contacts against the damping ratio, measured
// with MuJoCo 4.0.1 (time constant 0.02 s, timestep 0.002 s; nearly independent of mass and drop
// height). Below a damping ratio of 0.15 the contact becomes erratic and can create energy (0.05:
// a ball rebounds 4.6 times higher than it fell), so restitution is capped at ~0.68 (DECISIONS.md D56).
static const double BOUNCE_TABLE[][2] = {
	{ 0.15, 0.460 }, { 0.20, 0.354 }, { 0.25, 0.268 }, { 0.30, 0.205 }, { 0.40, 0.125 },
	{ 0.50, 0.077 }, { 0.60, 0.046 }, { 0.70, 0.026 }, { 0.80, 0.013 }, { 1.00, 0.0 },
};

double bounce_damping_ratio(double p_bounce) {
	double e2 = CLAMP(p_bounce, 0.0, 1.0);
	e2 *= e2;
	const int n = sizeof(BOUNCE_TABLE) / sizeof(BOUNCE_TABLE[0]);
	if (e2 >= BOUNCE_TABLE[0][1]) {
		static bool warned = false;
		if (!warned && e2 > BOUNCE_TABLE[0][1] + 1e-6) {
			warned = true;
			UtilityFunctions::push_warning(vformat("MuJoCo: a PhysicsMaterial bounce of %.2f is capped at %.2f in MuJoCo contacts (stiffer, less damped contacts become unstable).", p_bounce, Math::sqrt(BOUNCE_TABLE[0][1])));
		}
		return BOUNCE_TABLE[0][0];
	}
	for (int i = 0; i + 1 < n; i++) {
		if (e2 <= BOUNCE_TABLE[i][1] && e2 >= BOUNCE_TABLE[i + 1][1]) {
			double t = (BOUNCE_TABLE[i][1] - e2) / (BOUNCE_TABLE[i][1] - BOUNCE_TABLE[i + 1][1]);
			return BOUNCE_TABLE[i][0] + t * (BOUNCE_TABLE[i + 1][0] - BOUNCE_TABLE[i][0]);
		}
	}
	return 1.0;
}

void set_geom_bounce(mjModel *m, int g, double p_bounce) {
	if (g < 0 || g >= m->ngeom) {
		return;
	}
	bool bouncy = p_bounce > 0;
	m->geom_priority[g] = bouncy ? 1 : 0;
	m->geom_solref[mjNREF * g] = BOUNCE_TIMECONST;
	m->geom_solref[mjNREF * g + 1] = bouncy ? bounce_damping_ratio(p_bounce) : 1.0;
}

void set_spec_geom_bounce(mjsGeom *g, double p_bounce) {
	if (p_bounce <= 0) {
		return;
	}
	g->priority = 1;
	g->solref[0] = BOUNCE_TIMECONST;
	g->solref[1] = bounce_damping_ratio(p_bounce);
}

} // namespace godot_mujoco
