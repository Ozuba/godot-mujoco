#include "mujoco_handles.h"

#include "mj_util.h"
#include "mujoco_model_3d.h"
#include "mujoco_overrides.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/object.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>

namespace godot_mujoco {

// ---------------------------------------------------------------------------------------------
// Common

// A full 3 x nv Jacobian pair restricted to an instance's dofs, row-major, in its dof order
// (DECISIONS.md D59).
static Dictionary instance_jacobian(const mjtNum *jacp, const mjtNum *jacr, int nv, const std::vector<int> &dofs) {
	int n = (int)dofs.size();
	PackedFloat64Array lin, ang;
	lin.resize(3 * n);
	ang.resize(3 * n);
	for (int row = 0; row < 3; row++) {
		for (int k = 0; k < n; k++) {
			int c = dofs[k];
			lin.set(row * n + k, c >= 0 ? jacp[row * nv + c] : 0.0);
			ang.set(row * n + k, c >= 0 ? jacr[row * nv + c] : 0.0);
		}
	}
	Dictionary out;
	out["linear"] = lin;
	out["angular"] = ang;
	out["columns"] = n;
	return out;
}

void MujocoHandle::_setup(MujocoModel3D *p_instance, const String &p_name, mjtObj p_type) {
	instance_id = p_instance ? p_instance->get_instance_id() : ObjectID();
	name = p_name;
	type = p_type;
}

MujocoModel3D *MujocoHandle::get_instance() const {
	return Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(instance_id));
}

static const std::vector<int> *ids_for(const InstanceBinding *b, mjtObj type) {
	switch (type) {
		case mjOBJ_BODY:
			return &b->body;
		case mjOBJ_JOINT:
			return &b->joint;
		case mjOBJ_GEOM:
			return &b->geom;
		case mjOBJ_SITE:
			return &b->site;
		case mjOBJ_ACTUATOR:
			return &b->actuator;
		case mjOBJ_SENSOR:
			return &b->sensor;
		case mjOBJ_TENDON:
			return &b->tendon;
		default:
			return nullptr;
	}
}

bool MujocoHandle::resolve(Resolved &r, bool p_error) const {
	MujocoModel3D *inst = get_instance();
	if (!inst) {
		if (p_error) {
			ERR_PRINT(vformat("MuJoCo handle '%s': its instance was freed.", name));
		}
		return false;
	}
	InstanceBinding *b = inst->get_binding();
	if (!b) {
		if (p_error) {
			ERR_PRINT(vformat("MuJoCo handle '%s': instance '%s' is not in a compiled MuJoCo world.", name, inst->get_name()));
		}
		return false;
	}
	MujocoWorldState *w = inst->get_world_state();
	if (cached_generation != w->generation) {
		cached_generation = w->generation;
		cached_ref_id = mj_name2id(b->ref, type, name.utf8().get_data());
		const std::vector<int> *ids = ids_for(b, type);
		cached_id = (ids && cached_ref_id >= 0 && cached_ref_id < (int)ids->size()) ? (*ids)[cached_ref_id] : -1;
	}
	if (cached_id < 0) {
		if (p_error) {
			ERR_PRINT(vformat("MuJoCo handle: instance '%s' has no %s named '%s'.", inst->get_name(), mju_type2Str(type), name));
		}
		return false;
	}
	r.w = w;
	r.b = b;
	r.m = w->m;
	r.d = w->data_for_caller(); // the stepping data inside a controller (SPEC §7.6)
	r.id = cached_id;
	r.ref_id = cached_ref_id;
	return true;
}

bool MujocoHandle::resolve_for_write(Resolved &r) const {
	if (Engine::get_singleton()->is_editor_hint()) {
		ERR_PRINT("MuJoCo handles are read-only in the editor (SPEC section 9.3).");
		return false;
	}
	return resolve(r);
}

bool MujocoHandle::is_valid() const {
	Resolved r;
	return resolve(r, false);
}

void MujocoHandle::_bind_methods() {
	ClassDB::bind_method(D_METHOD("is_valid"), &MujocoHandle::is_valid);
	ClassDB::bind_method(D_METHOD("get_instance"), &MujocoHandle::get_instance);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "instance", PROPERTY_HINT_NODE_TYPE, "MujocoModel3D", PROPERTY_USAGE_NONE), "", "get_instance");
	ClassDB::bind_method(D_METHOD("get_name"), &MujocoHandle::get_name);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "name", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_READ_ONLY | PROPERTY_USAGE_EDITOR), "", "get_name");
}

#define RESOLVE_OR(ret)    \
	Resolved r;            \
	if (!resolve(r)) {     \
		return ret;        \
	}
#define RESOLVE_W_OR(ret)        \
	Resolved r;                  \
	if (!resolve_for_write(r)) { \
		return ret;              \
	}

// ---------------------------------------------------------------------------------------------
// MujocoBody

int MujocoBody::_free_joint(const Resolved &r) const {
	if (r.m->body_jntnum[r.id] > 0 && r.m->jnt_type[r.m->body_jntadr[r.id]] == mjJNT_FREE) {
		return r.m->body_jntadr[r.id];
	}
	return -1;
}

Transform3D MujocoBody::get_global_transform() const {
	RESOLVE_OR(Transform3D());
	return xform_from_mat(r.d->xpos + 3 * r.id, r.d->xmat + 9 * r.id);
}

void MujocoBody::set_global_transform(const Transform3D &p_transform) {
	RESOLVE_W_OR();
	int mocap = r.m->body_mocapid[r.id];
	int j = _free_joint(r);
	ERR_FAIL_COND_MSG(j < 0 && mocap < 0, vformat("MujocoBody '%s': global_transform is writable only for free bodies and mocap bodies.", name));
	r.w->begin_state_write();
	Frame f = Frame::from_transform(p_transform);
	if (mocap >= 0) {
		// A mocap body of the model (D68): MuJoCo moves it to mocap_pos / mocap_quat on the next
		// step; forward() updates its pose (and anything welded to it) right away.
		mju_copy3(r.d->mocap_pos + 3 * mocap, f.pos);
		mju_copy4(r.d->mocap_quat + 4 * mocap, f.quat);
		r.w->forward();
		return;
	}
	mjtNum *q = r.d->qpos + r.m->jnt_qposadr[j];
	mju_copy3(q, f.pos);
	mju_copy4(q + 3, f.quat);
	r.w->forward();
}

bool MujocoBody::is_mocap() const {
	Resolved r;
	if (!resolve(r, false)) {
		return false;
	}
	return r.m->body_mocapid[r.id] >= 0;
}

Vector3 MujocoBody::get_linear_velocity() const {
	RESOLVE_OR(Vector3());
	mjtNum v[6];
	mj_objectVelocity(r.m, r.d, mjOBJ_BODY, r.id, v, 0);
	return vec_from_mj(v + 3);
}

void MujocoBody::set_linear_velocity(const Vector3 &p_velocity) {
	RESOLVE_W_OR();
	r.w->begin_state_write();
	int j = _free_joint(r);
	ERR_FAIL_COND_MSG(j < 0, vformat("MujocoBody '%s': linear_velocity is writable only for free bodies.", name));
	vec_to_mj(p_velocity, r.d->qvel + r.m->jnt_dofadr[j]);
	r.w->forward();
}

Vector3 MujocoBody::get_angular_velocity() const {
	RESOLVE_OR(Vector3());
	mjtNum v[6];
	mj_objectVelocity(r.m, r.d, mjOBJ_BODY, r.id, v, 0);
	return vec_from_mj(v);
}

void MujocoBody::set_angular_velocity(const Vector3 &p_velocity) {
	RESOLVE_W_OR();
	r.w->begin_state_write();
	int j = _free_joint(r);
	ERR_FAIL_COND_MSG(j < 0, vformat("MujocoBody '%s': angular_velocity is writable only for free bodies.", name));
	// Free joint angular velocity is in the body frame.
	mjtNum w[3], qinv[4];
	vec_to_mj(p_velocity, w);
	mju_negQuat(qinv, r.d->qpos + r.m->jnt_qposadr[j] + 3);
	mju_rotVecQuat(r.d->qvel + r.m->jnt_dofadr[j] + 3, w, qinv);
	r.w->forward();
}

Vector3 MujocoBody::get_acceleration() const {
	RESOLVE_OR(Vector3());
	mj_rnePostConstraint(r.m, r.d);
	mjtNum a[6];
	mj_objectAcceleration(r.m, r.d, mjOBJ_BODY, r.id, a, 0);
	return vec_from_mj(a + 3); // includes the gravity offset, like an accelerometer
}

void MujocoBody::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	RESOLVE_W_OR();
	mjtNum *x = r.d->xfrc_applied + 6 * r.id;
	mjtNum f[3], p[3], arm[3], t[3];
	vec_to_mj(p_force, f);
	vec_to_mj(p_position, p);
	mju_sub3(arm, p, r.d->xipos + 3 * r.id);
	mju_cross(t, arm, f);
	mjtNum wrench[6] = { f[0], f[1], f[2], t[0], t[1], t[2] };
	(void)x;
	r.w->add_xfrc(r.d, r.id, wrench);
}

void MujocoBody::apply_torque(const Vector3 &p_torque) {
	RESOLVE_W_OR();
	mjtNum t[3];
	vec_to_mj(p_torque, t);
	mjtNum wrench[6] = { 0, 0, 0, t[0], t[1], t[2] };
	r.w->add_xfrc(r.d, r.id, wrench);
}

TypedArray<Dictionary> MujocoBody::get_contacts() const {
	TypedArray<Dictionary> out;
	RESOLVE_OR(out);
	for (int64_t i = 0; i < r.d->ncon; i++) {
		const mjContact &c = r.d->contact[i];
		if (c.geom[0] < 0 || c.geom[1] < 0) {
			continue;
		}
		int b0 = r.m->geom_bodyid[c.geom[0]];
		int b1 = r.m->geom_bodyid[c.geom[1]];
		if (b0 != r.id && b1 != r.id) {
			continue;
		}
		mjtNum f[6], fw[3];
		mj_contactForce(r.m, r.d, (int)i, f);
		mju_mulMatTVec(fw, c.frame, f, 3, 3); // contact frame -> world
		// The contact normal points from geom[0] to geom[1]; report it pointing into this body.
		double sign = (b1 == r.id) ? 1.0 : -1.0;
		int other = (b1 == r.id) ? b0 : b1;
		Dictionary dct;
		dct["position"] = vec_from_mj(c.pos);
		dct["normal"] = vec_from_mj(c.frame) * sign;
		dct["force"] = vec_from_mj(fw) * sign;
		dct["depth"] = -c.dist;
		Variant other_v;
		String other_name = mj_name(r.m, mjOBJ_BODY, other);
		int other_geom = b1 == r.id ? c.geom[0] : c.geom[1];
		if (other_geom < (int)r.w->geom_static.size() && r.w->geom_static[other_geom].is_valid()) {
			// Shared static geometry: the Godot body it came from (SPEC §5.4).
			Object *node = ObjectDB::get_instance(r.w->geom_static[other_geom]);
			other_v = node;
			other_name = node ? String(Object::cast_to<Node>(node)->get_name()) : String();
		} else if (other > 0 && other < (int)r.w->body_owner.size() && r.w->body_owner[other] >= 0) {
			InstanceBinding &ob = r.w->bindings[r.w->body_owner[other]];
			if (ob.node) {
				other_v = ob.node->body(other_name.trim_prefix(ob.prefix));
			}
		}
		dct["other"] = other_v;
		dct["other_name"] = other_name;
		out.push_back(dct);
	}
	return out;
}

double MujocoBody::get_mass() const {
	RESOLVE_OR(0.0);
	return r.m->body_mass[r.id];
}

double MujocoBody::get_subtree_mass() const {
	RESOLVE_OR(0.0);
	return r.m->body_subtreemass[r.id];
}

Dictionary MujocoBody::get_jacobian(const Variant &p_point) const {
	RESOLVE_OR(Dictionary());
	std::vector<mjtNum> jacp(3 * r.m->nv), jacr(3 * r.m->nv);
	mjtNum point[3];
	if (p_point.get_type() == Variant::VECTOR3) {
		vec_to_mj((Vector3)p_point, point);
	} else {
		mju_copy3(point, r.d->xipos + 3 * r.id); // the center of mass
	}
	mj_jac(r.m, r.d, jacp.data(), jacr.data(), point, r.id);
	return instance_jacobian(jacp.data(), jacr.data(), (int)r.m->nv, r.b->dof);
}

Vector3 MujocoBody::get_inertia() const {
	RESOLVE_OR(Vector3());
	return vec_from_mj(r.m->body_inertia + 3 * r.id);
}

void MujocoBody::set_contact_monitor(bool p_enabled) {
	if (contact_monitor == p_enabled) {
		return;
	}
	contact_monitor = p_enabled;
	contacts.clear();
	contacts_generation = UINT64_MAX;
	MujocoModel3D *inst = get_instance();
	ERR_FAIL_COND_MSG(!inst || !inst->get_world_state(), "MujocoBody.contact_monitor: the instance is not in a MuJoCo world.");
	Vector<Ref<MujocoBody>> &list = inst->get_world_state()->monitored;
	Ref<MujocoBody> self(this);
	if (p_enabled) {
		if (list.find(self) < 0) {
			list.push_back(self);
		}
	} else {
		list.erase(self);
	}
}

// Contacts of one body, keyed by the other body (or, for geoms on a world body, by the owning
// instance's world body: -1 - binding index).
static void contact_keys(MujocoWorldState *w, int body, std::vector<int64_t> &out) {
	out.clear();
	for (int64_t i = 0; i < w->d->ncon; i++) {
		const mjContact &c = w->d->contact[i];
		if (c.geom[0] < 0 || c.geom[1] < 0 || c.exclude != 0) {
			continue;
		}
		int b0 = w->m->geom_bodyid[c.geom[0]];
		int b1 = w->m->geom_bodyid[c.geom[1]];
		if (b0 != body && b1 != body) {
			continue;
		}
		int other = b0 == body ? b1 : b0;
		int og = b0 == body ? c.geom[1] : c.geom[0];
		int64_t key = other;
		if (og < (int)w->geom_static.size() && w->geom_static[og].is_valid()) {
			key = -(int64_t)(uint64_t)w->geom_static[og]; // a Godot body (shared, mirrored, adopted): its object id
		} else if (other == 0) {
			int owner = og < (int)w->geom_owner.size() ? w->geom_owner[og] : -1;
			key = -1 - owner;
		}
		if (std::find(out.begin(), out.end(), key) == out.end()) {
			out.push_back(key);
		}
	}
}

static Variant contact_other(MujocoWorldState *w, int64_t key) {
	if (key < -((int64_t)1 << 31)) {
		return ObjectDB::get_instance(ObjectID((uint64_t)(-key)));
	}
	int binding = -1;
	String name;
	if (key > 0) {
		binding = key < (int64_t)w->body_owner.size() ? w->body_owner[key] : -1;
		name = mj_name(w->m, mjOBJ_BODY, (int)key);
	} else {
		binding = (int)(-1 - key);
		name = "world";
	}
	if (binding < 0 || binding >= (int)w->bindings.size() || !w->bindings[binding].node) {
		return Variant();
	}
	InstanceBinding &b = w->bindings[binding];
	return b.node->body(name == "world" ? name : name.trim_prefix(b.prefix));
}

void MujocoBody::_update_contacts(MujocoWorldState *w) {
	Resolved r;
	if (!resolve(r, false) || !w->d) {
		return;
	}
	if (contacts_generation != w->generation) {
		// Body ids changed with a recompile; start over without emitting.
		contacts_generation = w->generation;
		contact_keys(w, r.id, contacts);
		return;
	}
	std::vector<int64_t> now;
	contact_keys(w, r.id, now);
	std::vector<int64_t> before = contacts;
	contacts = now;
	for (int64_t k : now) {
		if (std::find(before.begin(), before.end(), k) == before.end()) {
			emit_signal("contact_started", contact_other(w, k));
		}
	}
	for (int64_t k : before) {
		if (std::find(now.begin(), now.end(), k) == now.end()) {
			emit_signal("contact_ended", contact_other(w, k));
		}
	}
}

void MujocoBody::_bind_methods() {
	ClassDB::bind_method(D_METHOD("is_mocap"), &MujocoBody::is_mocap);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "mocap", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "is_mocap");
	ClassDB::bind_method(D_METHOD("set_contact_monitor", "enabled"), &MujocoBody::set_contact_monitor);
	ClassDB::bind_method(D_METHOD("get_contact_monitor"), &MujocoBody::get_contact_monitor);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "contact_monitor", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_contact_monitor", "get_contact_monitor");
	ADD_SIGNAL(MethodInfo("contact_started", PropertyInfo(Variant::OBJECT, "other")));
	ADD_SIGNAL(MethodInfo("contact_ended", PropertyInfo(Variant::OBJECT, "other")));
	ClassDB::bind_method(D_METHOD("get_global_transform"), &MujocoBody::get_global_transform);
	ClassDB::bind_method(D_METHOD("set_global_transform", "transform"), &MujocoBody::set_global_transform);
	ClassDB::bind_method(D_METHOD("get_linear_velocity"), &MujocoBody::get_linear_velocity);
	ClassDB::bind_method(D_METHOD("set_linear_velocity", "velocity"), &MujocoBody::set_linear_velocity);
	ClassDB::bind_method(D_METHOD("get_angular_velocity"), &MujocoBody::get_angular_velocity);
	ClassDB::bind_method(D_METHOD("set_angular_velocity", "velocity"), &MujocoBody::set_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_acceleration"), &MujocoBody::get_acceleration);
	ClassDB::bind_method(D_METHOD("apply_force", "force", "position"), &MujocoBody::apply_force);
	ClassDB::bind_method(D_METHOD("apply_torque", "torque"), &MujocoBody::apply_torque);
	ClassDB::bind_method(D_METHOD("get_contacts"), &MujocoBody::get_contacts);
	ClassDB::bind_method(D_METHOD("get_mass"), &MujocoBody::get_mass);
	ClassDB::bind_method(D_METHOD("get_subtree_mass"), &MujocoBody::get_subtree_mass);
	ClassDB::bind_method(D_METHOD("get_jacobian", "point"), &MujocoBody::get_jacobian, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("get_inertia"), &MujocoBody::get_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "global_transform", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_global_transform", "get_global_transform");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "linear_velocity", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_linear_velocity", "get_linear_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "angular_velocity", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_angular_velocity", "get_angular_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mass", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_mass");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "inertia", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_inertia");
}

// ---------------------------------------------------------------------------------------------
// MujocoJoint

Variant MujocoJoint::get_position() const {
	RESOLVE_OR(Variant());
	const mjtNum *q = r.d->qpos + r.m->jnt_qposadr[r.id];
	switch (r.m->jnt_type[r.id]) {
		case mjJNT_FREE:
			return xform_from_quat(q, q + 3);
		case mjJNT_BALL:
			return quat_from_mj(q);
		default:
			return q[0];
	}
}

void MujocoJoint::set_position(const Variant &p_value) {
	RESOLVE_W_OR();
	r.w->begin_state_write();
	mjtNum *q = r.d->qpos + r.m->jnt_qposadr[r.id];
	switch (r.m->jnt_type[r.id]) {
		case mjJNT_FREE: {
			ERR_FAIL_COND_MSG(p_value.get_type() != Variant::TRANSFORM3D, "Free joint position must be a Transform3D.");
			Frame f = Frame::from_transform(p_value);
			mju_copy3(q, f.pos);
			mju_copy4(q + 3, f.quat);
		} break;
		case mjJNT_BALL:
			ERR_FAIL_COND_MSG(p_value.get_type() != Variant::QUATERNION, "Ball joint position must be a Quaternion.");
			quat_to_mj(p_value, q);
			mju_normalize4(q);
			break;
		default:
			q[0] = (double)p_value;
	}
	r.w->forward();
}

Variant MujocoJoint::get_velocity() const {
	RESOLVE_OR(Variant());
	const mjtNum *v = r.d->qvel + r.m->jnt_dofadr[r.id];
	switch (r.m->jnt_type[r.id]) {
		case mjJNT_FREE: {
			// [linear, angular], both in the world frame (see DECISIONS.md D6).
			const mjtNum *q = r.d->qpos + r.m->jnt_qposadr[r.id];
			mjtNum w[3];
			mju_rotVecQuat(w, v + 3, q + 3);
			Array a;
			a.push_back(vec_from_mj(v));
			a.push_back(vec_from_mj(w));
			return a;
		}
		case mjJNT_BALL:
			return vec_from_mj(v); // local angular velocity
		default:
			return v[0];
	}
}

void MujocoJoint::set_velocity(const Variant &p_value) {
	RESOLVE_W_OR();
	r.w->begin_state_write();
	mjtNum *v = r.d->qvel + r.m->jnt_dofadr[r.id];
	switch (r.m->jnt_type[r.id]) {
		case mjJNT_FREE: {
			ERR_FAIL_COND_MSG(p_value.get_type() != Variant::ARRAY || ((Array)p_value).size() != 2, "Free joint velocity must be [linear, angular].");
			Array a = p_value;
			const mjtNum *q = r.d->qpos + r.m->jnt_qposadr[r.id];
			mjtNum w[3], qinv[4];
			vec_to_mj(a[0], v);
			vec_to_mj(a[1], w);
			mju_negQuat(qinv, q + 3);
			mju_rotVecQuat(v + 3, w, qinv);
		} break;
		case mjJNT_BALL:
			vec_to_mj(p_value, v);
			break;
		default:
			v[0] = (double)p_value;
	}
	r.w->forward();
}

Variant MujocoJoint::get_force() const {
	RESOLVE_OR(Variant());
	const mjtNum *f = r.d->qfrc_actuator + r.m->jnt_dofadr[r.id];
	switch (r.m->jnt_type[r.id]) {
		case mjJNT_FREE: {
			Array a;
			a.push_back(vec_from_mj(f));
			a.push_back(vec_from_mj(f + 3));
			return a;
		}
		case mjJNT_BALL:
			return vec_from_mj(f);
		default:
			return f[0];
	}
}

Vector2 MujocoJoint::get_limits() const {
	RESOLVE_OR(Vector2());
	if (!r.m->jnt_limited[r.id]) {
		return Vector2();
	}
	return Vector2(r.m->jnt_range[2 * r.id], r.m->jnt_range[2 * r.id + 1]);
}

int MujocoJoint::get_type() const {
	RESOLVE_OR(-1);
	return r.m->jnt_type[r.id];
}

int MujocoJoint::get_qpos_address() const {
	RESOLVE_OR(-1);
	return r.b->ref->jnt_qposadr[r.ref_id];
}

int MujocoJoint::get_dof_address() const {
	RESOLVE_OR(-1);
	return r.b->ref->jnt_dofadr[r.ref_id];
}

void MujocoJoint::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_position"), &MujocoJoint::get_position);
	ClassDB::bind_method(D_METHOD("set_position", "value"), &MujocoJoint::set_position);
	ClassDB::bind_method(D_METHOD("get_velocity"), &MujocoJoint::get_velocity);
	ClassDB::bind_method(D_METHOD("set_velocity", "value"), &MujocoJoint::set_velocity);
	ClassDB::bind_method(D_METHOD("get_force"), &MujocoJoint::get_force);
	ClassDB::bind_method(D_METHOD("get_limits"), &MujocoJoint::get_limits);
	ClassDB::bind_method(D_METHOD("get_type"), &MujocoJoint::get_type);
	ClassDB::bind_method(D_METHOD("get_qpos_address"), &MujocoJoint::get_qpos_address);
	ClassDB::bind_method(D_METHOD("get_dof_address"), &MujocoJoint::get_dof_address);
	ADD_PROPERTY(PropertyInfo(Variant::NIL, "position", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NIL_IS_VARIANT), "set_position", "get_position");
	ADD_PROPERTY(PropertyInfo(Variant::NIL, "velocity", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NIL_IS_VARIANT), "set_velocity", "get_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::NIL, "force", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NIL_IS_VARIANT), "", "get_force");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "limits", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_limits");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "type", PROPERTY_HINT_ENUM, "Free,Ball,Slide,Hinge", PROPERTY_USAGE_NONE), "", "get_type");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "qpos_address", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_qpos_address");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "dof_address", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_dof_address");
	BIND_ENUM_CONSTANT(TYPE_FREE);
	BIND_ENUM_CONSTANT(TYPE_BALL);
	BIND_ENUM_CONSTANT(TYPE_SLIDE);
	BIND_ENUM_CONSTANT(TYPE_HINGE);
}

// ---------------------------------------------------------------------------------------------
// MujocoActuator

double MujocoActuator::get_control() const {
	RESOLVE_OR(0.0);
	return r.d->ctrl[r.id];
}

void MujocoActuator::set_control(double p_value) {
	RESOLVE_W_OR();
	r.w->write_ctrl(r.d, r.id, p_value);
}

Vector2 MujocoActuator::get_control_range() const {
	RESOLVE_OR(Vector2());
	return Vector2(r.m->actuator_ctrlrange[2 * r.id], r.m->actuator_ctrlrange[2 * r.id + 1]);
}

double MujocoActuator::get_force() const {
	RESOLVE_OR(0.0);
	// MuJoCo 4 indexes forces by output: an SO3 actuator has three, which shifts every later actuator.
	return r.d->actuator_force[r.m->actuator_outadr[r.id]];
}

void MujocoActuator::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_control"), &MujocoActuator::get_control);
	ClassDB::bind_method(D_METHOD("set_control", "value"), &MujocoActuator::set_control);
	ClassDB::bind_method(D_METHOD("get_control_range"), &MujocoActuator::get_control_range);
	ClassDB::bind_method(D_METHOD("get_force"), &MujocoActuator::get_force);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "control", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_control", "get_control");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "control_range", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_control_range");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "force", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_force");
}

// ---------------------------------------------------------------------------------------------
// MujocoSite, MujocoSensor, MujocoGeom

Transform3D MujocoSite::get_global_transform() const {
	RESOLVE_OR(Transform3D());
	return xform_from_mat(r.d->site_xpos + 3 * r.id, r.d->site_xmat + 9 * r.id);
}

Dictionary MujocoSite::get_jacobian() const {
	RESOLVE_OR(Dictionary());
	std::vector<mjtNum> jacp(3 * r.m->nv), jacr(3 * r.m->nv);
	mj_jacSite(r.m, r.d, jacp.data(), jacr.data(), r.id);
	return instance_jacobian(jacp.data(), jacr.data(), (int)r.m->nv, r.b->dof);
}

void MujocoSite::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_global_transform"), &MujocoSite::get_global_transform);
	ClassDB::bind_method(D_METHOD("get_jacobian"), &MujocoSite::get_jacobian);
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "global_transform", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_global_transform");
}

PackedFloat64Array MujocoSensor::get_value() const {
	PackedFloat64Array out;
	RESOLVE_OR(out);
	int adr = r.m->sensor_adr[r.id];
	int dim = r.m->sensor_dim[r.id];
	out.resize(dim);
	for (int i = 0; i < dim; i++) {
		out.set(i, r.d->sensordata[adr + i]);
	}
	return out;
}

int MujocoSensor::get_type() const {
	RESOLVE_OR(-1);
	return r.m->sensor_type[r.id];
}

void MujocoSensor::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_value"), &MujocoSensor::get_value);
	ClassDB::bind_method(D_METHOD("get_type"), &MujocoSensor::get_type);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT64_ARRAY, "value", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_value");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "type", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_type");
}

Transform3D MujocoGeom::get_global_transform() const {
	RESOLVE_OR(Transform3D());
	return xform_from_mat(r.d->geom_xpos + 3 * r.id, r.d->geom_xmat + 9 * r.id);
}

Vector3 MujocoGeom::get_size() const {
	RESOLVE_OR(Vector3());
	return vec_from_mj(r.m->geom_size + 3 * r.id);
}

Vector3 MujocoGeom::get_friction() const {
	RESOLVE_OR(Vector3());
	return vec_from_mj(r.m->geom_friction + 3 * r.id);
}

void MujocoGeom::set_friction(const Vector3 &p_friction) {
	RESOLVE_W_OR();
	r.w->wait_for_model_write();
	vec_to_mj(p_friction, r.w->m->geom_friction + 3 * r.id);
}

int MujocoGeom::get_collision_layer() const {
	RESOLVE_OR(0);
	return r.m->geom_contype[r.id];
}

void MujocoGeom::set_collision_layer(int p_layer) {
	RESOLVE_W_OR();
	r.w->wait_for_model_write();
	r.w->m->geom_contype[r.id] = p_layer;
	refresh_body_collision(r.w->m, r.w->m->geom_bodyid[r.id]);
}

int MujocoGeom::get_collision_mask() const {
	RESOLVE_OR(0);
	return r.m->geom_conaffinity[r.id];
}

void MujocoGeom::set_collision_mask(int p_mask) {
	RESOLVE_W_OR();
	r.w->wait_for_model_write();
	r.w->m->geom_conaffinity[r.id] = p_mask;
	refresh_body_collision(r.w->m, r.w->m->geom_bodyid[r.id]);
}

void MujocoGeom::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_global_transform"), &MujocoGeom::get_global_transform);
	ClassDB::bind_method(D_METHOD("get_size"), &MujocoGeom::get_size);
	ClassDB::bind_method(D_METHOD("get_friction"), &MujocoGeom::get_friction);
	ClassDB::bind_method(D_METHOD("set_friction", "friction"), &MujocoGeom::set_friction);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &MujocoGeom::get_collision_layer);
	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &MujocoGeom::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &MujocoGeom::get_collision_mask);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "mask"), &MujocoGeom::set_collision_mask);
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "global_transform", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_global_transform");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "size", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_size");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "friction", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_friction", "get_friction");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS, "", PROPERTY_USAGE_NONE), "set_collision_layer", "get_collision_layer");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS, "", PROPERTY_USAGE_NONE), "set_collision_mask", "get_collision_mask");
}

// ---------------------------------------------------------------------------------------------
// MujocoTendon (DECISIONS.md D69)

double MujocoTendon::get_length() const {
	RESOLVE_OR(0.0);
	return r.d->ten_length[r.id];
}

double MujocoTendon::get_velocity() const {
	RESOLVE_OR(0.0);
	return r.d->ten_velocity[r.id];
}

bool MujocoTendon::is_limited() const {
	RESOLVE_OR(false);
	return r.m->tendon_limited[r.id];
}

Vector2 MujocoTendon::get_limits() const {
	RESOLVE_OR(Vector2());
	if (!r.m->tendon_limited[r.id]) {
		return Vector2();
	}
	return Vector2(r.m->tendon_range[2 * r.id], r.m->tendon_range[2 * r.id + 1]);
}

double MujocoTendon::get_actuator_force() const {
	RESOLVE_OR(0.0);
	// Actuators with this tendon as transmission: force along the tendon = gear * actuator force.
	double f = 0.0;
	for (int a = 0; a < r.m->nu; a++) {
		if (r.m->actuator_trntype[a] == mjTRN_TENDON && r.m->actuator_trnid[2 * a] == r.id) {
			int o = r.m->actuator_outadr[a]; // per force output in MuJoCo 4
			f += r.m->actuator_gear[6 * o] * r.d->actuator_force[o];
		}
	}
	return f;
}

double MujocoTendon::get_limit_force() const {
	RESOLVE_OR(0.0);
	double f = 0.0;
	for (int i = 0; i < r.d->nefc; i++) {
		if (r.d->efc_type[i] == mjCNSTR_LIMIT_TENDON && r.d->efc_id[i] == r.id) {
			f += r.d->efc_force[i];
		}
	}
	return f;
}

PackedVector3Array MujocoTendon::get_path() const {
	PackedVector3Array out;
	RESOLVE_OR(out);
	int adr = r.d->ten_wrapadr[r.id], num = r.d->ten_wrapnum[r.id];
	for (int j = adr; j < adr + num; j++) {
		if (r.d->wrap_obj[j] != -2) { // -2: pulley, not a point
			out.push_back(vec_from_mj(r.d->wrap_xpos + 3 * j));
		}
	}
	return out;
}

void MujocoTendon::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_length"), &MujocoTendon::get_length);
	ClassDB::bind_method(D_METHOD("get_velocity"), &MujocoTendon::get_velocity);
	ClassDB::bind_method(D_METHOD("is_limited"), &MujocoTendon::is_limited);
	ClassDB::bind_method(D_METHOD("get_limits"), &MujocoTendon::get_limits);
	ClassDB::bind_method(D_METHOD("get_actuator_force"), &MujocoTendon::get_actuator_force);
	ClassDB::bind_method(D_METHOD("get_limit_force"), &MujocoTendon::get_limit_force);
	ClassDB::bind_method(D_METHOD("get_path"), &MujocoTendon::get_path);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "length", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_length");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "velocity", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "limited", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "is_limited");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "limits", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_limits");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "actuator_force", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_actuator_force");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "limit_force", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "", "get_limit_force");
}

// ---------------------------------------------------------------------------------------------
// Equality (DECISIONS.md D60)

void MujocoEquality::_setup_world(uint64_t p_world, const String &p_name) {
	world_scope = p_world;
	name = p_name;
	type = mjOBJ_EQUALITY;
}

bool MujocoEquality::resolve(Resolved &r, bool p_error) const {
	MujocoWorldState *w = nullptr;
	InstanceBinding *b = nullptr;
	String full = name;
	if (world_scope) {
		w = MujocoServer::get_singleton() ? MujocoServer::get_singleton()->get_world(world_scope, false) : nullptr;
	} else if (MujocoModel3D *inst = get_instance()) {
		b = inst->get_binding();
		w = b ? inst->get_world_state() : nullptr;
		full = b ? b->prefix + name : name;
	}
	if (!w || !w->m) {
		if (p_error) {
			ERR_PRINT(vformat("MuJoCo equality '%s': not in a compiled MuJoCo world (yet).", name));
		}
		return false;
	}
	if (cached_generation != w->generation) {
		cached_generation = w->generation;
		cached_id = mj_name2id(w->m, mjOBJ_EQUALITY, full.utf8().get_data());
	}
	if (cached_id < 0) {
		if (p_error) {
			ERR_PRINT(vformat("MuJoCo: no equality named '%s' in the world (an equality added with add_weld/add_connect needs a recompile first).", name));
		}
		return false;
	}
	r.w = w;
	r.b = b;
	r.m = w->m;
	r.d = w->data_for_caller();
	r.id = cached_id;
	return true;
}

bool MujocoEquality::is_active() const {
	RESOLVE_OR(false);
	return r.d->eq_active[r.id] != 0;
}

void MujocoEquality::set_active(bool p_active) {
	RESOLVE_W_OR();
	r.w->begin_state_write();
	r.w->data_for_caller()->eq_active[r.id] = p_active ? 1 : 0;
	r.w->forward();
}

// Activates the constraint; for welds and connects between bodies, first sets its target to the
// bodies' current relative pose, so they're held where they are (a grasp, a latch).
void MujocoEquality::activate(bool p_hold_current_pose) {
	RESOLVE_W_OR();
	int t = r.m->eq_type[r.id];
	if (p_hold_current_pose && r.m->eq_objtype[r.id] == mjOBJ_BODY && (t == mjEQ_WELD || t == mjEQ_CONNECT)) {
		r.w->wait_for_model_write();
		const mjData *d = r.w->data_for_caller();
		int b1 = r.m->eq_obj1id[r.id], b2 = r.m->eq_obj2id[r.id];
		// The constraint point P is the lighter body's center of mass (the world counts as infinitely
		// heavy): the position part then holds that body's weight directly. Anywhere else, its weight
		// acts on a lever that only the soft orientation part resists, and a held object swings
		// (measured: 0.6 m away, 0.65 m of drift; at P, 0.4 mm; D63 corrects D60).
		// Weld data: [0:3] P in body 2's frame, [3:6] P in body 1's frame, [6:10] q1^-1 q2.
		// Connect data: [0:3] P in body 1's frame, [3:6] P in body 2's frame.
		auto heavy = [&](int b) { return b == 0 ? INFINITY : r.m->body_subtreemass[b]; };
		const mjtNum *P = d->xipos + 3 * (heavy(b2) <= heavy(b1) ? b2 : b1);
		mjtNum q1i[4], q2i[4], dp[3], in1[3], in2[3], qr[4];
		mju_negQuat(q1i, d->xquat + 4 * b1);
		mju_negQuat(q2i, d->xquat + 4 * b2);
		mju_sub3(dp, P, d->xpos + 3 * b1);
		mju_rotVecQuat(in1, dp, q1i);
		mju_sub3(dp, P, d->xpos + 3 * b2);
		mju_rotVecQuat(in2, dp, q2i);
		mjtNum *data = r.m->eq_data + mjNEQDATA * r.id;
		if (t == mjEQ_WELD) {
			mju_copy3(data, in2);
			mju_copy3(data + 3, in1);
			mju_mulQuat(qr, q1i, d->xquat + 4 * b2);
			mju_copy4(data + 6, qr);
		} else {
			mju_copy3(data, in1);
			mju_copy3(data + 3, in2);
		}
	}
	set_active(true);
}

PackedFloat64Array MujocoEquality::get_data() const {
	PackedFloat64Array out;
	RESOLVE_OR(out);
	out.resize(mjNEQDATA);
	for (int k = 0; k < mjNEQDATA; k++) {
		out.set(k, r.m->eq_data[mjNEQDATA * r.id + k]);
	}
	return out;
}

void MujocoEquality::set_data(const PackedFloat64Array &p_data) {
	RESOLVE_W_OR();
	ERR_FAIL_COND_MSG(p_data.size() != mjNEQDATA, vformat("MujocoEquality.set_data: expected %d values.", mjNEQDATA));
	r.w->wait_for_model_write();
	for (int k = 0; k < mjNEQDATA; k++) {
		r.m->eq_data[mjNEQDATA * r.id + k] = p_data[k];
	}
}

int MujocoEquality::get_type() const {
	RESOLVE_OR(-1);
	return r.m->eq_type[r.id];
}

void MujocoEquality::_bind_methods() {
	ClassDB::bind_method(D_METHOD("is_active"), &MujocoEquality::is_active);
	ClassDB::bind_method(D_METHOD("set_active", "active"), &MujocoEquality::set_active);
	ClassDB::bind_method(D_METHOD("activate", "hold_current_pose"), &MujocoEquality::activate, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_data"), &MujocoEquality::get_data);
	ClassDB::bind_method(D_METHOD("set_data", "data"), &MujocoEquality::set_data);
	ClassDB::bind_method(D_METHOD("get_type"), &MujocoEquality::get_type);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "active", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_active", "is_active");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT64_ARRAY, "data", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_data", "get_data");
	BIND_ENUM_CONSTANT(TYPE_CONNECT);
	BIND_ENUM_CONSTANT(TYPE_WELD);
	BIND_ENUM_CONSTANT(TYPE_JOINT);
	BIND_ENUM_CONSTANT(TYPE_TENDON);
	BIND_ENUM_CONSTANT(TYPE_FLEX);
}

} // namespace godot_mujoco
