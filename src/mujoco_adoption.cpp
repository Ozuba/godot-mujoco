// Adoption (SPEC §7.5): a Godot RigidBody3D inside a robot's interaction volume is handed to
// MuJoCo (a spare free body takes its shape, mass properties, pose and velocities, and the Godot
// body is frozen and driven from MuJoCo), and handed back when it has left every volume and slowed
// down. Momentum is carried over exactly, up to Godot's single-precision storage.
#include "mujoco_model_3d.h"
#include "mujoco_contact_params.h"
#include "mujoco_overrides.h"
#include "mujoco_world.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/capsule_shape3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/physics_direct_body_state3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/physics_material.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>

namespace godot_mujoco {

extern thread_local mjData *g_step_data;

static const mjtNum ADOPT_PARK[3] = { 0, -20000, 0 };

static int adopt_type(const String &p_name) {
	if (p_name == "box") {
		return mjGEOM_BOX;
	}
	if (p_name == "sphere") {
		return mjGEOM_SPHERE;
	}
	if (p_name == "capsule") {
		return mjGEOM_CAPSULE;
	}
	if (p_name == "cylinder") {
		return mjGEOM_CYLINDER;
	}
	return -1;
}

static std::vector<ShapeDesc> body_shapes(RigidBody3D *rb) {
	// Shapes are direct children, so their own transform is their pose relative to the body: exact
	// and stable while the body moves (it also keys exact slots).
	std::vector<ShapeDesc> out;
	for (int i = 0; i < rb->get_child_count(); i++) {
		CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(rb->get_child(i));
		if (cs && !cs->is_disabled() && cs->get_shape().is_valid()) {
			out.push_back({ cs->get_shape(), cs->get_transform() });
		}
	}
	return out;
}

// Bodies with identical shapes (same resources at the same poses) share exact slots.
static String shapes_key(const std::vector<ShapeDesc> &p_shapes) {
	String key;
	for (const ShapeDesc &s : p_shapes) {
		key += vformat("%d@%s;", (int64_t)s.shape->get_instance_id(), String(Variant(s.local)));
	}
	return key;
}

// ---------------------------------------------------------------------------------------------
// Slots (compiled into the world)

void MujocoWorldState::_add_adoption_slots(mjSpec *p_spec) {
	adopt_slots.clear();
	mjsBody *world = mjs_findBody(p_spec, "world");
	auto add_body = [&](const String &p_name) {
		mjsBody *b = mjs_addBody(world, nullptr);
		mjs_setName(b->element, p_name.utf8().get_data());
		mju_copy3(b->pos, ADOPT_PARK);
		b->gravcomp = 1; // parked spares don't fall; adopted ones get 1 - gravity_scale
		mjs_addFreeJoint(b);
		return b;
	};
	Array types = settings.adoption_pool.keys();
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		int type = adopt_type(type_name);
		if (type < 0) {
			UtilityFunctions::push_warning("MuJoCo: adoption_pool: unknown shape type '" + type_name + "' (box, sphere, capsule, cylinder).");
			continue;
		}
		int count = settings.adoption_pool[type_name];
		for (int i = 0; i < count; i++) {
			String name = vformat("__pool/adopt/%s/%d", type_name, i);
			mjsBody *b = add_body(name);
			mjsGeom *g = mjs_addGeom(b, nullptr);
			mjs_setName(g->element, (name + "/geom").utf8().get_data());
			g->type = (mjtGeom)type;
			g->size[0] = g->size[1] = g->size[2] = 0.05;
			g->contype = 0;
			g->conaffinity = 0;
			g->group = 5;
			AdoptSlot slot;
			slot.type = type;
			adopt_slots.push_back(slot);
		}
	}
	// Exact slots: bodies with the exact shapes of "exact" Godot bodies seen so far.
	int k = 0;
	for (const KeyValue<String, ExactShapes> &kv : exact_registry) {
		for (int j = 0; j < kv.value.slots; j++, k++) {
			String name = vformat("__adopt/exact/%d", k);
			mjsBody *b = add_body(name);
			PackedStringArray warnings;
			add_godot_shapes(p_spec, b, kv.value.shapes, name, warnings);
			for (const String &w : warnings) {
				UtilityFunctions::push_warning("MuJoCo exact adoption: " + w);
			}
			AdoptSlot slot;
			slot.exact_key = kv.key;
			adopt_slots.push_back(slot);
		}
	}
}

void MujocoWorldState::_bind_adoption_slots() {
	int pool_index = 0, exact_index = 0;
	Array types = settings.adoption_pool.keys();
	std::vector<String> pool_names;
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		if (adopt_type(type_name) < 0) {
			continue;
		}
		int count = settings.adoption_pool[type_name];
		for (int i = 0; i < count; i++) {
			pool_names.push_back(vformat("__pool/adopt/%s/%d", type_name, i));
		}
	}
	for (AdoptSlot &slot : adopt_slots) {
		String name = slot.type >= 0 ? pool_names[pool_index++] : vformat("__adopt/exact/%d", exact_index++);
		slot.body = mj_name2id(m, mjOBJ_BODY, name.utf8().get_data());
		slot.used = false;
		if (slot.body < 0) {
			continue;
		}
		int j = m->body_jntadr[slot.body];
		slot.qpos = m->jnt_qposadr[j];
		slot.dof = m->jnt_dofadr[j];
		slot.geom_local.clear();
		for (int g = m->body_geomadr[slot.body]; g < m->body_geomadr[slot.body] + m->body_geomnum[slot.body]; g++) {
			Frame f;
			mju_copy3(f.pos, m->geom_pos + 3 * g);
			mju_copy4(f.quat, m->geom_quat + 4 * g);
			slot.geom_local.push_back(f);
		}
	}
}

int MujocoWorldState::_adopted_index(ObjectID p_node) const {
	for (size_t i = 0; i < adopted.size(); i++) {
		if (adopted[i].node == p_node) {
			return (int)i;
		}
	}
	return -1;
}

// ---------------------------------------------------------------------------------------------
// Handover

// The primitive that best stands in for a set of shapes: a single primitive maps exactly;
// otherwise whichever of box, sphere, capsule and cylinder, fitted to the shapes' bounds in the body
// frame, has the volume closest to the shapes' own volume (SPEC §7.5 "approximate").
struct PrimitiveFit {
	bool exact = false; // a single primitive, represented exactly
	int type = mjGEOM_BOX;
	mjtNum size[3] = { 0.05, 0.05, 0.05 };
	Transform3D local;
};

static PrimitiveFit fit_primitive(const std::vector<ShapeDesc> &p_shapes) {
	PrimitiveFit f;
	const Basis z_to_y = Basis(Vector3(1, 0, 0), -Math::PI / 2.0);
	if (p_shapes.size() == 1) {
		const ShapeDesc &sd = p_shapes[0];
		Vector3 s = sd.local.basis.get_scale();
		bool uniform = Math::abs(s.x - s.y) <= 1e-4 * Math::abs(s.x) && Math::abs(s.x - s.z) <= 1e-4 * Math::abs(s.x);
		Transform3D local(sd.local.basis.orthonormalized(), sd.local.origin);
		if (uniform) {
			if (BoxShape3D *b = Object::cast_to<BoxShape3D>(sd.shape.ptr())) {
				Vector3 h = b->get_size() * 0.5f * s.x;
				f.type = mjGEOM_BOX;
				f.size[0] = h.x;
				f.size[1] = h.y;
				f.size[2] = h.z;
				f.local = local;
				f.exact = true;
				return f;
			}
			if (SphereShape3D *sp = Object::cast_to<SphereShape3D>(sd.shape.ptr())) {
				f.type = mjGEOM_SPHERE;
				f.size[0] = sp->get_radius() * s.x;
				f.local = local;
				f.exact = true;
				return f;
			}
			if (CapsuleShape3D *c = Object::cast_to<CapsuleShape3D>(sd.shape.ptr())) {
				f.type = mjGEOM_CAPSULE;
				f.size[0] = c->get_radius() * s.x;
				f.size[1] = MAX(0.0, c->get_height() * 0.5 - c->get_radius()) * s.x;
				f.local = Transform3D(local.basis * z_to_y, local.origin);
				f.exact = true;
				return f;
			}
			if (CylinderShape3D *c = Object::cast_to<CylinderShape3D>(sd.shape.ptr())) {
				f.type = mjGEOM_CYLINDER;
				f.size[0] = c->get_radius() * s.x;
				f.size[1] = c->get_height() * 0.5 * s.x;
				f.local = Transform3D(local.basis * z_to_y, local.origin);
				f.exact = true;
				return f;
			}
		}
	}
	// Bounds and volume of everything, in the body frame.
	AABB bounds;
	bool first = true;
	double volume = 0;
	auto add_point = [&](const Vector3 &p) {
		bounds = first ? AABB(p, Vector3()) : bounds.expand(p);
		first = false;
	};
	for (const ShapeDesc &sd : p_shapes) {
		Vector3 s = sd.local.basis.get_scale();
		double scale3 = Math::abs(s.x * s.y * s.z);
		PackedVector3Array pts;
		if (BoxShape3D *b = Object::cast_to<BoxShape3D>(sd.shape.ptr())) {
			Vector3 h = b->get_size() * 0.5f;
			for (int k = 0; k < 8; k++) {
				pts.push_back(Vector3(k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z));
			}
			volume += 8.0 * h.x * h.y * h.z * scale3;
		} else if (SphereShape3D *sp = Object::cast_to<SphereShape3D>(sd.shape.ptr())) {
			double r = sp->get_radius();
			for (int k = 0; k < 8; k++) {
				pts.push_back(Vector3(k & 1 ? r : -r, k & 2 ? r : -r, k & 4 ? r : -r));
			}
			volume += 4.0 / 3.0 * Math::PI * r * r * r * scale3;
		} else if (CapsuleShape3D *c = Object::cast_to<CapsuleShape3D>(sd.shape.ptr())) {
			double r = c->get_radius(), h = c->get_height() * 0.5;
			for (int k = 0; k < 8; k++) {
				pts.push_back(Vector3(k & 1 ? r : -r, k & 2 ? h : -h, k & 4 ? r : -r));
			}
			volume += (Math::PI * r * r * (2 * h - 2 * r) + 4.0 / 3.0 * Math::PI * r * r * r) * scale3;
		} else if (CylinderShape3D *c = Object::cast_to<CylinderShape3D>(sd.shape.ptr())) {
			double r = c->get_radius(), h = c->get_height() * 0.5;
			for (int k = 0; k < 8; k++) {
				pts.push_back(Vector3(k & 1 ? r : -r, k & 2 ? h : -h, k & 4 ? r : -r));
			}
			volume += Math::PI * r * r * 2 * h * scale3;
		} else if (ConvexPolygonShape3D *cv = Object::cast_to<ConvexPolygonShape3D>(sd.shape.ptr())) {
			pts = cv->get_points();
			AABB a;
			for (int k = 0; k < pts.size(); k++) {
				a = k == 0 ? AABB(pts[k], Vector3()) : a.expand(pts[k]);
			}
			volume += 0.5 * a.get_volume() * scale3; // a convex hull fills roughly half its box
		}
		for (const Vector3 &p : pts) {
			add_point(sd.local.xform(p));
		}
	}
	if (first) {
		return f;
	}
	Vector3 h = bounds.size * 0.5f;
	Vector3 c = bounds.get_center();
	int axis = h.x >= h.y && h.x >= h.z ? 0 : (h.y >= h.z ? 1 : 2); // long axis
	double lr = Math::sqrt(MAX(h[(axis + 1) % 3] * h[(axis + 1) % 3], h[(axis + 2) % 3] * h[(axis + 2) % 3]));
	double cand[4] = {
		8.0 * h.x * h.y * h.z, // box
		4.0 / 3.0 * Math::PI * MAX(h.x, MAX(h.y, h.z)) * MAX(h.x, MAX(h.y, h.z)) * MAX(h.x, MAX(h.y, h.z)), // sphere
		Math::PI * lr * lr * MAX(0.0, 2.0 * h[axis] - 2.0 * lr) + 4.0 / 3.0 * Math::PI * lr * lr * lr, // capsule
		Math::PI * lr * lr * 2.0 * h[axis], // cylinder
	};
	int best = 0;
	for (int i = 1; i < 4; i++) {
		if (Math::abs(cand[i] - volume) < Math::abs(cand[best] - volume)) {
			best = i;
		}
	}
	// Rotation taking MuJoCo's z axis to the long axis of the bounds.
	Basis to_axis;
	if (axis == 0) {
		to_axis = Basis(Vector3(0, 1, 0), Math::PI / 2.0);
	} else if (axis == 1) {
		to_axis = z_to_y;
	}
	switch (best) {
		case 0:
			f.type = mjGEOM_BOX;
			f.size[0] = h.x;
			f.size[1] = h.y;
			f.size[2] = h.z;
			f.local = Transform3D(Basis(), c);
			break;
		case 1:
			f.type = mjGEOM_SPHERE;
			f.size[0] = MAX(h.x, MAX(h.y, h.z));
			f.local = Transform3D(Basis(), c);
			break;
		case 2:
			f.type = mjGEOM_CAPSULE;
			f.size[0] = lr;
			f.size[1] = MAX(0.0, h[axis] - lr);
			f.local = Transform3D(to_axis, c);
			break;
		default:
			f.type = mjGEOM_CYLINDER;
			f.size[0] = lr;
			f.size[1] = h[axis];
			f.local = Transform3D(to_axis, c);
			break;
	}
	return f;
}

// Linear momentum and angular momentum about the world origin of a rigid body.
static void momentum(double mass, const mjtNum com[3], const mjtNum v_com[3], const mjtNum inertia_world[9], const mjtNum w[3], mjtNum P[3], mjtNum L[3]) {
	mjtNum Iw[3], cxv[3];
	mju_mulMatVec3(Iw, inertia_world, w);
	mju_cross(cxv, com, v_com);
	for (int i = 0; i < 3; i++) {
		P[i] = mass * v_com[i];
		L[i] = Iw[i] + mass * cxv[i];
	}
}

static double rel_err(const mjtNum a[3], const mjtNum b[3]) {
	mjtNum d[3];
	mju_sub3(d, a, b);
	double n = MAX(mju_norm3(a), mju_norm3(b));
	return n > 1e-12 ? mju_norm3(d) / n : mju_norm3(d);
}

// The world inertia tensor of a slot body in mjModel/mjData terms, and its com and com velocity.
static void slot_dynamics(const mjModel *m, const mjData *d, const mjtNum *qpos, const mjtNum *qvel, int body,
		mjtNum com[3], mjtNum v_com[3], mjtNum w[3], mjtNum Iw[9]) {
	mjtNum R[9], Ri[9], RR[9], D[9] = { 0 }, tmp[9];
	mju_quat2Mat(R, qpos + 3);
	mju_quat2Mat(Ri, m->body_iquat + 4 * body);
	mju_mulMatMat(RR, R, Ri, 3, 3, 3);
	for (int i = 0; i < 3; i++) {
		D[4 * i] = m->body_inertia[3 * body + i];
	}
	mju_mulMatMat(tmp, RR, D, 3, 3, 3);
	mju_mulMatMatT(Iw, tmp, RR, 3, 3, 3);
	mjtNum off[3];
	mju_mulMatVec3(off, R, m->body_ipos + 3 * body);
	mju_add3(com, qpos, off);
	mju_mulMatVec3(w, R, qvel + 3);
	mjtNum wxo[3];
	mju_cross(wxo, w, off);
	mju_add3(v_com, qvel, wxo);
}

// A Godot rigid body's mass properties and state, in double precision (SPEC §7.5).
struct GodotBodyState {
	Frame f; // body origin pose
	mjtNum R[9];
	double mass = 0;
	mjtNum Iw[9]; // world inertia tensor about the center of mass
	mjtNum off[3]; // center of mass offset from the origin, world frame
	mjtNum v_com[3], w[3]; // center of mass velocity, world angular velocity
	// The spare's frame on the body (SPEC §7.5): at the center of mass, along the principal axes, so
	// the spare is a "simple" MuJoCo body (diagonal inertia, MuJoCo's fast path) and exact.
	Frame P;
	mjtNum principal[3]; // principal moments
};

static bool read_godot_body(PhysicsDirectBodyState3D *st, GodotBodyState &r) {
	r.f = Frame::from_transform(st->get_transform());
	mju_quat2Mat(r.R, r.f.quat);
	if (st->get_inverse_mass() <= 0) {
		return false;
	}
	r.mass = 1.0 / (double)st->get_inverse_mass();
	Basis iinv = st->get_inverse_inertia_tensor();
	const mjtNum a[9] = { iinv[0][0], iinv[0][1], iinv[0][2], iinv[1][0], iinv[1][1], iinv[1][2], iinv[2][0], iinv[2][1], iinv[2][2] };
	// Invert the symmetric 3x3 (Godot stores the inverse).
	mjtNum det = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
	if (mju_abs(det) < 1e-300) {
		return false;
	}
	mjtNum *I = r.Iw;
	I[0] = (a[4] * a[8] - a[5] * a[7]) / det;
	I[1] = (a[2] * a[7] - a[1] * a[8]) / det;
	I[2] = (a[1] * a[5] - a[2] * a[4]) / det;
	I[3] = (a[5] * a[6] - a[3] * a[8]) / det;
	I[4] = (a[0] * a[8] - a[2] * a[6]) / det;
	I[5] = (a[2] * a[3] - a[0] * a[5]) / det;
	I[6] = (a[3] * a[7] - a[4] * a[6]) / det;
	I[7] = (a[1] * a[6] - a[0] * a[7]) / det;
	I[8] = (a[0] * a[4] - a[1] * a[3]) / det;
	vec_to_mj(st->get_center_of_mass(), r.off); // from the origin, world frame
	vec_to_mj(st->get_linear_velocity(), r.v_com);
	vec_to_mj(st->get_angular_velocity(), r.w);
	mjtNum Ib[9], tmp[9], eigvec[9];
	mju_mulMatTMat(tmp, r.R, r.Iw, 3, 3, 3);
	mju_mulMatMat(Ib, tmp, r.R, 3, 3, 3); // body frame: R^T Iw R
	for (int i = 0; i < 3; i++) {
		for (int j = i + 1; j < 3; j++) {
			Ib[3 * i + j] = Ib[3 * j + i] = 0.5 * (Ib[3 * i + j] + Ib[3 * j + i]);
		}
	}
	mju_eig3(r.principal, eigvec, r.P.quat, Ib);
	mju_normalize4(r.P.quat);
	mju_mulMatTVec3(r.P.pos, r.R, r.off);
	return true;
}

// Writes a Godot body's mass properties into a free spare, whose frame is the body's principal frame.
static void write_slot_mass(mjModel *m, int b, int dof, const GodotBodyState &g, double gravcomp) {
	const mjtNum zero[3] = { 0, 0, 0 }, ident[4] = { 1, 0, 0, 0 };
	set_free_body_mass(m, b, dof, g.mass, g.principal, zero, ident);
	m->body_gravcomp[b] = gravcomp;
}

// The spare's state from the Godot body's: its pose is the body's pose times P; the free joint's
// linear velocity is that of its origin, the center of mass; its angular velocity is in its frame.
static void write_slot_state(mjtNum *qpos, mjtNum *qvel, const GodotBodyState &g) {
	Frame pose = g.f.mul(g.P);
	mju_copy3(qpos, pose.pos);
	mju_copy4(qpos + 3, pose.quat);
	mju_copy3(qvel, g.v_com);
	mjtNum Rp[9];
	mju_quat2Mat(Rp, pose.quat);
	mju_mulMatTVec3(qvel + 3, Rp, g.w);
}

// The Godot body's pose from its spare's.
static Transform3D godot_pose(const mjtNum *qpos, const Frame &P) {
	Frame spare;
	mju_copy3(spare.pos, qpos);
	mju_copy4(spare.quat, qpos + 3);
	Frame f = spare.mul(P.inverse());
	return xform_from_quat(f.pos, f.quat);
}

// Places a spare geom given its pose on the Godot body.
static void place_slot_geom(mjModel *m, int g, const Frame &p_on_body, const Frame &P) {
	Frame f = P.inverse().mul(p_on_body);
	mju_copy3(m->geom_pos + 3 * g, f.pos);
	mju_copy4(m->geom_quat + 4 * g, f.quat);
	// MuJoCo skips geom_pos / geom_quat for geoms compiled at their body's frame (geom_sameframe);
	// spares are compiled that way, so without this the geom takes the spare's (principal) frame.
	m->geom_sameframe[g] = mjSAMEFRAME_NONE;
}

bool MujocoWorldState::adopt(Node *p_body, bool p_report_failure) {
	// Threaded stepping: a call from a script writes the latest state and hands it to the worker;
	// during tick preparation d already is the simulation data.
	bool external = d_back && !in_threaded_prepare && !g_step_data;
	if (external) {
		begin_state_write();
	}
	bool ok = _adopt(p_body, p_report_failure);
	if (external) {
		forward();
	}
	return ok;
}

bool MujocoWorldState::_adopt(Node *p_body, bool p_report_failure) {
	RigidBody3D *rb = Object::cast_to<RigidBody3D>(p_body);
	ERR_FAIL_NULL_V_MSG(rb, false, "MuJoCo adoption: only RigidBody3D nodes can be adopted.");
	if (!m || !d || !rb->is_inside_tree() || _adopted_index(ObjectID(rb->get_instance_id())) >= 0) {
		return false;
	}
	String policy = rb->get_meta("mujoco_adoption", "approximate");
	if (policy == "never") {
		return false;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectBodyState3D *st = ps->body_get_direct_state(rb->get_rid());
	if (!st) {
		return false;
	}
	std::vector<ShapeDesc> shapes = body_shapes(rb);
	if (shapes.empty()) {
		return false;
	}
	int slot = -1;
	PrimitiveFit fit;
	if (policy == "exact") {
		String key = shapes_key(shapes);
		for (size_t i = 0; i < adopt_slots.size(); i++) {
			if (!adopt_slots[i].used && adopt_slots[i].exact_key == key && adopt_slots[i].body >= 0) {
				slot = (int)i;
				break;
			}
		}
		if (slot < 0) {
			// A dedicated body with the exact shapes: one recompile, reused afterwards (SPEC §7.5).
			ExactShapes &ex = exact_registry[key];
			if (ex.shapes.empty()) {
				ex.shapes = shapes;
			}
			int compiled = 0;
			for (const AdoptSlot &as : adopt_slots) {
				compiled += as.exact_key == key ? 1 : 0;
			}
			if (ex.slots > compiled) {
				return false; // a slot is already being compiled
			}
			ex.slots = compiled + 1;
			mark_dirty(vformat("exact adoption slot for '%s'", rb->get_name()));
			return false;
		}
	} else {
		fit = fit_primitive(shapes);
		for (size_t i = 0; i < adopt_slots.size(); i++) {
			if (!adopt_slots[i].used && adopt_slots[i].type == fit.type && adopt_slots[i].body >= 0) {
				slot = (int)i;
				break;
			}
		}
		if (slot < 0) {
			if (p_report_failure && !warned_adopt_pool_empty) {
				warned_adopt_pool_empty = true;
				UtilityFunctions::push_warning(vformat("MuJoCo: the adoption pool has no free %s spare for '%s'; it stays mirrored (raise adoption_pool).",
						mju_type2Str(mjOBJ_GEOM), rb->get_name()));
			}
			return false;
		}
	}
	AdoptSlot &s = adopt_slots[slot];
	int b = s.body;
	int g0 = m->body_geomadr[b], gn = m->body_geomnum[b];
	GodotBodyState g;
	if (!read_godot_body(st, g)) {
		return false;
	}
	if (s.type >= 0) {
		mju_copy3(m->geom_size + 3 * g0, fit.size);
		place_slot_geom(m, g0, Frame::from_transform(fit.local), g.P);
		update_geom_bounds(m, g0);
	} else {
		for (int k = 0; k < gn && k < (int)s.geom_local.size(); k++) {
			place_slot_geom(m, g0 + k, s.geom_local[k], g.P);
		}
	}
	ContactParams contact = read_contact_params(rb); // material and metadata (D65)
	ObjectID node_id(rb->get_instance_id());
	for (int g = g0; g < g0 + gn; g++) {
		m->geom_contype[g] = (int)rb->get_collision_layer();
		m->geom_conaffinity[g] = (int)rb->get_collision_mask();
		apply_contact_params(m, g, contact);
		if (g < (int)geom_static.size()) {
			geom_static[g] = node_id; // contacts report the Godot body
		}
	}
	refresh_body_collision(m, b);

	// Mass properties and state from Godot's physics state, so momentum carries over exactly.
	write_slot_mass(m, b, s.dof, g, 1.0 - rb->get_gravity_scale());
	mjtNum *qpos = d->qpos + s.qpos;
	mjtNum *qvel = d->qvel + s.dof;
	write_slot_state(qpos, qvel, g);
	const Frame &f = g.f;
	const mjtNum *off = g.off;
	const mjtNum *v_com = g.v_com;
	const mjtNum *w = g.w;
	const mjtNum *Iw = g.Iw;
	double mass = g.mass;

	// Momentum before (Godot's state) and after (MuJoCo's), for the handover check.
	mjtNum com_g[3], Pg[3], Lg[3];
	mju_add3(com_g, f.pos, off);
	momentum(mass, com_g, v_com, Iw, w, Pg, Lg);
	mjtNum com_m[3], vcm[3], wm[3], Iwm[9], Pm[3], Lm[3];
	slot_dynamics(m, d, qpos, qvel, b, com_m, vcm, wm, Iwm);
	momentum(m->body_mass[b], com_m, vcm, Iwm, wm, Pm, Lm);
	last_handover = Dictionary();
	last_handover["direction"] = "godot_to_mujoco";
	last_handover["body"] = rb;
	last_handover["linear_rel_error"] = rel_err(Pg, Pm);
	last_handover["angular_rel_error"] = rel_err(Lg, Lm);
	last_handover["linear_momentum"] = vec_from_mj(Pm);

	// Hand over: the Godot body is frozen and driven from MuJoCo; its mirror is removed.
	int coupled_index = _coupled_index(node_id);
	if (coupled_index >= 0) {
		_uncouple(coupled_index); // MuJoCo takes over completely
	}
	rb->set_freeze_mode(RigidBody3D::FREEZE_MODE_KINEMATIC);
	rb->set_freeze_enabled(true);
	int mirror = _mirror_index(node_id);
	if (mirror >= 0) {
		_release_mirror(mirror);
	}
	pending_mirrors.erase(std::remove(pending_mirrors.begin(), pending_mirrors.end(), node_id), pending_mirrors.end());
	s.used = true;
	Adopted a;
	a.node = node_id;
	a.rid = rb->get_rid();
	a.slot = slot;
	a.P = g.P;
	adopted.push_back(a);
	adoptions++;
	if (world_node) {
		world_node->emit_signal("body_adopted", rb);
	}
	return true;
}

void MujocoWorldState::_release_index(size_t p_index, bool p_emit) {
	Adopted a = adopted[p_index];
	adopted.erase(adopted.begin() + p_index);
	AdoptSlot &s = adopt_slots[a.slot];
	int b = s.body;
	RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(a.node));
	if (m && d && b >= 0) {
		mjtNum *qpos = d->qpos + s.qpos;
		mjtNum *qvel = d->qvel + s.dof;
		mjtNum com[3], v_com[3], w[3], Iw[9];
		slot_dynamics(m, d, qpos, qvel, b, com, v_com, w, Iw);
		if (rb && rb->is_inside_tree()) {
			Transform3D T = godot_pose(qpos, a.P);
			rb->set_freeze_enabled(false);
			PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
			ps->body_set_state(a.rid, PhysicsServer3D::BODY_STATE_TRANSFORM, T);
			ps->body_set_state(a.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY, vec_from_mj(v_com));
			ps->body_set_state(a.rid, PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY, vec_from_mj(w));
			rb->set_global_transform(T);
			// Momentum after, from what Godot stores (single precision), for the handover check.
			mjtNum P[3], L[3], Pg[3], Lg[3], vg[3], wg[3];
			momentum(m->body_mass[b], com, v_com, Iw, w, P, L);
			vec_to_mj(vec_from_mj(v_com), vg);
			vec_to_mj(vec_from_mj(w), wg);
			momentum(m->body_mass[b], com, vg, Iw, wg, Pg, Lg);
			last_handover = Dictionary();
			last_handover["direction"] = "mujoco_to_godot";
			last_handover["body"] = rb;
			last_handover["linear_rel_error"] = rel_err(P, Pg);
			last_handover["angular_rel_error"] = rel_err(L, Lg);
			last_handover["linear_momentum"] = vec_from_mj(P);
		}
		// Park the spare.
		mju_copy3(qpos, ADOPT_PARK);
		mjtNum ident[4] = { 1, 0, 0, 0 };
		mju_copy4(qpos + 3, ident);
		mju_zero(qvel, 6);
		m->body_gravcomp[b] = 1;
		for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
			m->geom_contype[g] = 0;
			m->geom_conaffinity[g] = 0;
			set_geom_bounce(m, g, 0.0);
			if (g < (int)geom_static.size()) {
				geom_static[g] = ObjectID();
			}
		}
		refresh_body_collision(m, b);
	}
	s.used = false;
	releases++;
	if (rb && rb->is_inside_tree()) {
		pending_mirrors.push_back(a.node); // mirrored again
		if (p_emit && world_node) {
			world_node->emit_signal("body_released", rb);
		}
	}
}

void MujocoWorldState::release(Node *p_body) {
	int i = p_body ? _adopted_index(ObjectID(p_body->get_instance_id())) : -1;
	if (i < 0) {
		return;
	}
	bool external = d_back && !in_threaded_prepare && !g_step_data;
	if (external) {
		begin_state_write(); // release from the latest state
	}
	_release_index(i, true);
	if (external) {
		forward();
	}
}

Array MujocoWorldState::get_adopted_bodies() const {
	Array out;
	for (const Adopted &a : adopted) {
		out.push_back(ObjectDB::get_instance(a.node));
	}
	return out;
}

// ---------------------------------------------------------------------------------------------
// Per tick

// Interaction volumes (SPEC §7.4): one sphere query per collision-bearing body of each instance
// with interaction_radius > 0, filtered to adoptable_layers.
void MujocoWorldState::_adoption_pass() {
	if (!m || !d || (adopt_slots.empty() && adopted.empty())) {
		return;
	}
	World3D *w = Object::cast_to<World3D>(ObjectDB::get_instance(ObjectID(world_id)));
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (!w || !ps) {
		return;
	}
	PhysicsDirectSpaceState3D *space = w->get_direct_space_state();
	if (!space) {
		return;
	}
	if (!query_sphere.is_valid()) {
		query_sphere = ps->sphere_shape_create();
	}
	for (Adopted &a : adopted) {
		a.in_volume = false;
	}
	std::vector<RigidBody3D *> candidates;
	Ref<PhysicsShapeQueryParameters3D> q;
	q.instantiate();
	q->set_shape_rid(query_sphere);
	q->set_collision_mask((uint32_t)settings.adoptable_layers);
	q->set_collide_with_areas(false);
	q->set_collide_with_bodies(true);
	// Proxies are never adopted, and testing a sphere against their hulls (hundreds of faces) costs
	// far more than the rest of the query: every link's volume overlaps its neighbours' proxies.
	TypedArray<RID> exclude;
	for (const Proxy &p : proxies) {
		exclude.push_back(p.body);
	}
	q->set_exclude(exclude);
	for (const InstanceBinding &bi : bindings) {
		if (!bi.node || bi.node->get_interaction_radius() <= 0) {
			continue;
		}
		double grow = bi.node->get_interaction_radius();
		for (int64_t rb = 1; rb < bi.ref->nbody; rb++) {
			int wb = bi.body[rb];
			if (wb <= 0) {
				continue;
			}
			double radius = -1;
			for (int g = m->body_geomadr[wb]; g >= 0 && g < m->body_geomadr[wb] + m->body_geomnum[wb]; g++) {
				if (m->geom_contype[g] || m->geom_conaffinity[g]) {
					mjtNum dvec[3];
					mju_sub3(dvec, d->geom_xpos + 3 * g, d->xpos + 3 * wb);
					radius = MAX(radius, mju_norm3(dvec) + m->geom_rbound[g]);
				}
			}
			if (radius < 0) {
				continue;
			}
			ps->shape_set_data(query_sphere, radius + grow);
			q->set_transform(Transform3D(Basis(), vec_from_mj(d->xpos + 3 * wb)));
			TypedArray<Dictionary> hits = space->intersect_shape(q, 32);
			for (int h = 0; h < hits.size(); h++) {
				Dictionary hit = hits[h];
				RigidBody3D *body = Object::cast_to<RigidBody3D>((Object *)hit.get("collider", Variant()));
				if (!body) {
					continue; // proxies report MujocoBody handles; static bodies aren't adopted
				}
				int ai = _adopted_index(ObjectID(body->get_instance_id()));
				if (ai >= 0) {
					adopted[ai].in_volume = true;
				} else if (std::find(candidates.begin(), candidates.end(), body) == candidates.end()) {
					candidates.push_back(body);
				}
			}
		}
	}
	for (RigidBody3D *c : candidates) {
		if (!c->is_freeze_enabled()) {
			_adopt(c, true); // called within the tick: d is the simulation data
		}
	}
	// Release bodies that left every volume and stayed slow for release_ticks ticks.
	for (int i = (int)adopted.size() - 1; i >= 0; i--) {
		Adopted &a = adopted[i];
		if (!ObjectDB::get_instance(a.node)) {
			_release_index(i, false);
			continue;
		}
		const AdoptSlot &s = adopt_slots[a.slot];
		mjtNum com[3], v_com[3], wv[3], Iw[9];
		slot_dynamics(m, d, d->qpos + s.qpos, d->qvel + s.dof, s.body, com, v_com, wv, Iw);
		bool slow = mju_norm3(v_com) < settings.release_speed && mju_norm3(wv) < 10 * settings.release_speed;
		a.quiet_ticks = (!a.in_volume && slow) ? a.quiet_ticks + 1 : 0;
		if (a.quiet_ticks >= settings.release_ticks) {
			_release_index(i, true);
		}
	}
}

// Adopted Godot bodies follow their MuJoCo spares, through the physics server (SPEC §7.2, §7.5).
void MujocoWorldState::_drive_adopted() {
	if (adopted.empty()) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (const Adopted &a : adopted) {
		const AdoptSlot &s = adopt_slots[a.slot];
		Transform3D T = godot_pose(d->qpos + s.qpos, a.P);
		ps->body_set_state(a.rid, PhysicsServer3D::BODY_STATE_TRANSFORM, T);
		if (RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(a.node))) {
			rb->set_global_transform(T);
		}
	}
}

// ---------------------------------------------------------------------------------------------
// Carrying adopted bodies across recompiles



void MujocoWorldState::_capture_adopted(std::vector<AdoptCarry> &r_carry) const {
	r_carry.clear();
	if (!m || !d) {
		return;
	}
	for (const Adopted &a : adopted) {
		const AdoptSlot &s = adopt_slots[a.slot];
		AdoptCarry c;
		c.a = a;
		c.type = s.type;
		c.exact_key = s.exact_key;
		mju_copy(c.qpos, d->qpos + s.qpos, 7);
		mju_copy(c.qvel, d->qvel + s.dof, 6);
		int b = s.body;
		c.mass = m->body_mass[b];
		mju_copy3(c.inertia, m->body_inertia + 3 * b);
		mju_copy3(c.ipos, m->body_ipos + 3 * b);
		mju_copy4(c.iquat, m->body_iquat + 4 * b);
		c.gravcomp = m->body_gravcomp[b];
		c.invweight[0] = m->body_invweight0[2 * b];
		c.invweight[1] = m->body_invweight0[2 * b + 1];
		int g = m->body_geomadr[b];
		mju_copy3(c.gsize, m->geom_size + 3 * g);
		mju_copy3(c.gpos, m->geom_pos + 3 * g);
		mju_copy4(c.gquat, m->geom_quat + 4 * g);
		c.contype = m->geom_contype[g];
		c.conaffinity = m->geom_conaffinity[g];
		r_carry.push_back(c);
	}
}

void MujocoWorldState::_restore_adopted(const std::vector<AdoptCarry> &p_carry) {
	adopted.clear();
	for (const AdoptCarry &c : p_carry) {
		int slot = -1;
		for (size_t i = 0; i < adopt_slots.size(); i++) {
			const AdoptSlot &s = adopt_slots[i];
			if (!s.used && s.body >= 0 && s.type == c.type && s.exact_key == c.exact_key) {
				slot = (int)i;
				break;
			}
		}
		RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(c.a.node));
		if (slot < 0 || !rb) {
			if (rb) {
				rb->set_freeze_enabled(false); // no slot in the new world: back to Godot
				pending_mirrors.push_back(c.a.node);
			}
			continue;
		}
		AdoptSlot &s = adopt_slots[slot];
		int b = s.body;
		ContactParams contact = read_contact_params(rb); // re-read: metadata may have changed (D65)
		set_free_body_mass(m, b, s.dof, c.mass, c.inertia, c.ipos, c.iquat);
		m->body_gravcomp[b] = c.gravcomp;
		for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
			if (s.type >= 0) {
				mju_copy3(m->geom_size + 3 * g, c.gsize);
				mju_copy3(m->geom_pos + 3 * g, c.gpos);
				mju_copy4(m->geom_quat + 4 * g, c.gquat);
				m->geom_sameframe[g] = mjSAMEFRAME_NONE;
				update_geom_bounds(m, g);
			} else if (g - m->body_geomadr[b] < (int)s.geom_local.size()) {
				place_slot_geom(m, g, s.geom_local[g - m->body_geomadr[b]], c.a.P);
			}
			m->geom_contype[g] = c.contype;
			m->geom_conaffinity[g] = c.conaffinity;
			apply_contact_params(m, g, contact);
			if (g < (int)geom_static.size()) {
				geom_static[g] = c.a.node;
			}
		}
		refresh_body_collision(m, b);
		mju_copy(d->qpos + s.qpos, c.qpos, 7);
		mju_copy(d->qvel + s.dof, c.qvel, 6);
		s.used = true;
		Adopted a = c.a;
		a.slot = slot;
		adopted.push_back(a);
	}
}

} // namespace godot_mujoco

// ---------------------------------------------------------------------------------------------
// Reaction coupling (DECISIONS.md D53)

namespace godot_mujoco {

static const mjtNum COUPLE_PARK[3] = { 0, -30000, 0 };

void MujocoWorldState::_add_coupling_slots(mjSpec *p_spec, const std::vector<String> &p_mirror_bodies) {
	couple_slots.clear();
	mjsBody *world = mjs_findBody(p_spec, "world");
	std::vector<String> names;
	Array types = settings.coupling_pool.keys();
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		int type = adopt_type(type_name);
		if (type < 0) {
			UtilityFunctions::push_warning("MuJoCo: coupling_pool: unknown shape type '" + type_name + "' (box, sphere, capsule, cylinder).");
			continue;
		}
		int count = settings.coupling_pool[type_name];
		for (int i = 0; i < count; i++) {
			String name = vformat("__pool/couple/%s/%d", type_name, i);
			mjsBody *b = mjs_addBody(world, nullptr);
			mjs_setName(b->element, name.utf8().get_data());
			mju_copy3(b->pos, COUPLE_PARK);
			b->gravcomp = 1; // Godot applies gravity to the body; the spare carries only contacts
			mjs_addFreeJoint(b);
			mjsGeom *g = mjs_addGeom(b, nullptr);
			mjs_setName(g->element, (name + "/geom").utf8().get_data());
			g->type = (mjtGeom)type;
			g->size[0] = g->size[1] = g->size[2] = 0.05;
			g->contype = 0;
			g->conaffinity = 0;
			g->group = 5;
			CoupleSlot slot;
			slot.type = type;
			couple_slots.push_back(slot);
			names.push_back(name);
		}
	}
	// Exact slots: the real shapes of coupled bodies that a single primitive can't represent (D64).
	int k = 0;
	for (const KeyValue<String, ExactShapes> &kv : couple_exact_registry) {
		for (int j = 0; j < kv.value.slots; j++, k++) {
			String name = vformat("__couple/exact/%d", k);
			mjsBody *b = mjs_addBody(world, nullptr);
			mjs_setName(b->element, name.utf8().get_data());
			mju_copy3(b->pos, COUPLE_PARK);
			b->gravcomp = 1;
			mjs_addFreeJoint(b);
			PackedStringArray warnings;
			add_godot_shapes(p_spec, b, kv.value.shapes, name, warnings);
			for (const String &w : warnings) {
				UtilityFunctions::push_warning("MuJoCo exact coupling: " + w);
			}
			CoupleSlot slot;
			slot.exact_key = kv.key;
			couple_slots.push_back(slot);
			names.push_back(name);
		}
	}
	// In MuJoCo a coupled body touches MuJoCo's bodies and static geoms, and shared Godot static
	// geometry (whose impulse is kept out of what goes back to Godot, D61); not other mirrors, other
	// coupled bodies or adopted bodies, whose contacts Godot resolves (adopted ones are frozen there).
	std::vector<String> others = p_mirror_bodies;
	for (const String &prefix : { String("__pool/mirror/"), String("__pool/adopt/"), String("__adopt/exact/") }) { // __couple/exact/ are in names
		for (mjsElement *e = mjs_firstElement(p_spec, mjOBJ_BODY); e; e = mjs_nextElement(p_spec, e)) {
			String n = String::utf8(mjs_getString(mjs_getName(e)));
			if (n.begins_with(prefix)) {
				others.push_back(n);
			}
		}
	}
	auto exclude = [&](const String &a, const String &b) {
		mjsExclude *x = mjs_addExclude(p_spec);
		mjs_setString(x->bodyname1, a.utf8().get_data());
		mjs_setString(x->bodyname2, b.utf8().get_data());
	};
	for (size_t i = 0; i < names.size(); i++) {
		for (size_t j = i + 1; j < names.size(); j++) {
			exclude(names[i], names[j]);
		}
		for (const String &o : others) {
			exclude(names[i], o);
		}
	}
}

void MujocoWorldState::_bind_coupling_slots() {
	coupled.clear();
	static_body = mj_name2id(m, mjOBJ_BODY, "__static");
	int index = 0;
	Array types = settings.coupling_pool.keys();
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		if (adopt_type(type_name) < 0) {
			continue;
		}
		int count = settings.coupling_pool[type_name];
		for (int i = 0; i < count && index < (int)couple_slots.size(); i++, index++) {
			CoupleSlot &slot = couple_slots[index];
			slot.body = mj_name2id(m, mjOBJ_BODY, vformat("__pool/couple/%s/%d", type_name, i).utf8().get_data());
			slot.used = false;
			if (slot.body < 0) {
				continue;
			}
			int j = m->body_jntadr[slot.body];
			slot.qpos = m->jnt_qposadr[j];
			slot.dof = m->jnt_dofadr[j];
			slot.geom = m->body_geomadr[slot.body];
			slot.geom_count = m->body_geomnum[slot.body];
		}
	}
	for (int k = 0; index < (int)couple_slots.size(); index++, k++) {
		CoupleSlot &slot = couple_slots[index];
		slot.body = mj_name2id(m, mjOBJ_BODY, vformat("__couple/exact/%d", k).utf8().get_data());
		slot.used = false;
		slot.geom_local.clear();
		if (slot.body < 0) {
			continue;
		}
		int j = m->body_jntadr[slot.body];
		slot.qpos = m->jnt_qposadr[j];
		slot.dof = m->jnt_dofadr[j];
		slot.geom = m->body_geomadr[slot.body];
		slot.geom_count = m->body_geomnum[slot.body];
		for (int g = slot.geom; g < slot.geom + slot.geom_count; g++) {
			Frame f;
			mju_copy3(f.pos, m->geom_pos + 3 * g);
			mju_copy4(f.quat, m->geom_quat + 4 * g);
			slot.geom_local.push_back(f);
		}
	}
}

int MujocoWorldState::_coupled_index(ObjectID p_node) const {
	for (size_t i = 0; i < coupled.size(); i++) {
		if (coupled[i].node == p_node) {
			return (int)i;
		}
	}
	return -1;
}

namespace {
struct BodySphere {
	Vector3 center;
	double radius;
};
} // namespace

// Bounding spheres of the bodies a coupled body can touch in MuJoCo: the instances' bodies and the
// adopted spares.
static void mujoco_body_spheres(const mjModel *m, const mjData *d, const std::vector<InstanceBinding> &p_bindings, std::vector<BodySphere> &r_out) {
	r_out.clear();
	auto add = [&](int wb) {
		double radius = -1;
		for (int g = m->body_geomadr[wb]; g >= 0 && g < m->body_geomadr[wb] + m->body_geomnum[wb]; g++) {
			if (m->geom_contype[g] || m->geom_conaffinity[g]) {
				mjtNum dv[3];
				mju_sub3(dv, d->geom_xpos + 3 * g, d->xpos + 3 * wb);
				radius = MAX(radius, mju_norm3(dv) + m->geom_rbound[g]);
			}
		}
		if (radius > 0) {
			r_out.push_back({ vec_from_mj(d->xpos + 3 * wb), radius });
		}
	};
	for (const InstanceBinding &bi : p_bindings) {
		if (!bi.ref) {
			continue;
		}
		for (int64_t rb = 1; rb < bi.ref->nbody; rb++) {
			int wb = bi.body[rb];
			if (wb > 0) {
				add(wb);
			}
		}
	}
	// Flexes that collide: their vertex bodies have no geoms, so without these Godot bodies near a
	// cloth were only mirrored, and each engine saw the other's object as immovable (D74).
	for (int f = 0; f < m->nflex; f++) {
		if (!m->flex_contype[f] && !m->flex_conaffinity[f]) {
			continue;
		}
		const mjtNum *xp = d->flexvert_xpos + 3 * m->flex_vertadr[f];
		int n = m->flex_vertnum[f];
		if (n == 0) {
			continue;
		}
		Vector3 lo = vec_from_mj(xp), hi = lo;
		for (int v = 1; v < n; v++) {
			Vector3 p = vec_from_mj(xp + 3 * v);
			lo = lo.min(p);
			hi = hi.max(p);
		}
		r_out.push_back({ (lo + hi) * 0.5f, 0.5 * (double)(hi - lo).length() + m->flex_radius[f] });
	}
}

static bool near_any(const std::vector<BodySphere> &p_spheres, const Vector3 &p_center, double p_radius) {
	for (const BodySphere &s : p_spheres) {
		double r = s.radius + p_radius;
		if ((s.center - p_center).length_squared() < r * r) {
			return true;
		}
	}
	return false;
}

bool MujocoWorldState::_couple(size_t p_mirror) {
	Mirror &mi = mirrors[p_mirror];
	RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(mi.node));
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectBodyState3D *st = rb ? ps->body_get_direct_state(rb->get_rid()) : nullptr;
	if (!st) {
		return false;
	}
	std::vector<ShapeDesc> shapes = body_shapes(rb);
	if (shapes.empty()) {
		return false;
	}
	PrimitiveFit fit = fit_primitive(shapes);
	int slot = -1;
	if (!fit.exact) {
		// Several shapes, convex or triangle meshes: a spare with the body's real shapes, compiled once per set
		// of shapes in the background (D64). The fitted primitive stands in until then.
		String key = shapes_key(shapes);
		for (size_t i = 0; i < couple_slots.size() && slot < 0; i++) {
			if (!couple_slots[i].used && couple_slots[i].exact_key == key && couple_slots[i].body >= 0) {
				slot = (int)i;
			}
		}
		if (slot < 0) {
			ExactShapes &ex = couple_exact_registry[key];
			if (ex.shapes.empty()) {
				ex.shapes = shapes;
			}
			int compiled = 0;
			for (const CoupleSlot &cs : couple_slots) {
				compiled += cs.exact_key == key ? 1 : 0;
			}
			if (ex.slots <= compiled) {
				ex.slots = compiled + 1;
				mark_dirty(vformat("exact coupling slot for '%s'", rb->get_name()));
			}
		}
	}
	for (size_t i = 0; i < couple_slots.size() && slot < 0; i++) {
		if (!couple_slots[i].used && couple_slots[i].type == fit.type && couple_slots[i].body >= 0) {
			slot = (int)i;
		}
	}
	if (slot < 0) {
		if (!warned_couple_pool_empty) {
			warned_couple_pool_empty = true;
			UtilityFunctions::push_warning(vformat("MuJoCo: the coupling pool has no free spare for '%s'; it touches MuJoCo bodies as a massless mirror meanwhile (raise coupling_pool).", rb->get_name()));
		}
		return false;
	}
	GodotBodyState g;
	if (!read_godot_body(st, g)) {
		return false;
	}
	CoupleSlot &s = couple_slots[slot];
	int b = s.body;
	if (s.type >= 0) {
		mju_copy3(m->geom_size + 3 * s.geom, fit.size);
		place_slot_geom(m, s.geom, Frame::from_transform(fit.local), g.P);
		update_geom_bounds(m, s.geom);
	} else {
		for (int k = 0; k < s.geom_count && k < (int)s.geom_local.size(); k++) {
			place_slot_geom(m, s.geom + k, s.geom_local[k], g.P);
		}
	}
	ContactParams contact = read_contact_params(rb); // material and metadata (D65)
	for (int sg = s.geom; sg < s.geom + s.geom_count; sg++) {
		m->geom_contype[sg] = (int)mi.layer;
		m->geom_conaffinity[sg] = (int)mi.mask;
		apply_contact_params(m, sg, contact);
		if (sg < (int)geom_static.size()) {
			geom_static[sg] = mi.node; // contacts report the Godot body
		}
	}
	// The spare feels the body's gravity, so its contact dynamics are the body's; gravity's impulse is
	// taken out of what goes back to Godot, which applies its own.
	write_slot_mass(m, b, s.dof, g, 1.0 - rb->get_gravity_scale());
	refresh_body_collision(m, b);

	// Its massless mirror stops colliding meanwhile.
	for (int mg : mi.geoms) {
		m->geom_contype[mg] = 0;
		m->geom_conaffinity[mg] = 0;
	}
	for (int mg : mi.geoms) {
		refresh_body_collision(m, m->geom_bodyid[mg]);
	}

	Coupled c;
	c.node = mi.node;
	c.rid = rb->get_rid();
	c.slot = slot;
	c.mass = g.mass;
	c.P = g.P;
	c.gravity_scale = rb->get_gravity_scale();
	c.radius = fit.local.origin.length() + mju_norm3(fit.size);
	// Godot stops resolving its contacts with the robots' proxies and the adopted bodies: MuJoCo
	// resolves them, with both masses.
	for (const Proxy &p : proxies) {
		ps->body_add_collision_exception(c.rid, p.body);
		c.exceptions.push_back(p.body);
	}
	for (const Adopted &a : adopted) {
		ps->body_add_collision_exception(c.rid, a.rid);
		c.exceptions.push_back(a.rid);
	}
	s.used = true;
	coupled.push_back(c);
	couplings++;
	return true;
}

void MujocoWorldState::_uncouple(size_t p_index) {
	wait_for_model_write();
	Coupled c = coupled[p_index];
	coupled.erase(coupled.begin() + p_index);
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (c.rid.is_valid() && ObjectDB::get_instance(c.node)) {
		for (const RID &r : c.exceptions) {
			ps->body_remove_collision_exception(c.rid, r);
		}
	}
	CoupleSlot &s = couple_slots[c.slot];
	if (m && d && s.body >= 0) {
		mjtNum ident[4] = { 1, 0, 0, 0 };
		for (mjData *dd : { d, d_back }) {
			if (dd) {
				mju_copy3(dd->qpos + s.qpos, COUPLE_PARK);
				mju_copy4(dd->qpos + s.qpos + 3, ident);
				mju_zero(dd->qvel + s.dof, 6);
			}
		}
		for (int sg = s.geom; sg < s.geom + s.geom_count; sg++) {
			m->geom_contype[sg] = 0;
			m->geom_conaffinity[sg] = 0;
			set_geom_bounce(m, sg, 0.0);
			if (sg < (int)geom_static.size()) {
				geom_static[sg] = ObjectID();
			}
		}
		refresh_body_collision(m, s.body);
	}
	s.used = false;
	// Its mirror collides again.
	int mi = _mirror_index(c.node);
	if (mi >= 0 && m) {
		for (int mg : mirrors[mi].geoms) {
			m->geom_contype[mg] = (int)mirrors[mi].layer;
			m->geom_conaffinity[mg] = (int)mirrors[mi].mask;
		}
		for (int mg : mirrors[mi].geoms) {
			refresh_body_collision(m, m->geom_bodyid[mg]);
		}
	}
}

void MujocoWorldState::_uncouple_all() {
	while (!coupled.empty()) {
		_uncouple(coupled.size() - 1);
	}
}

// After each substep (contacts and forces of that step): the impulse shared static geometry gave
// each coupled spare, and its moment about the origin.
void MujocoWorldState::_accumulate_static_impulses(mjData *p_data) {
	if (static_acc.empty()) {
		return;
	}
	double dt = m->opt.timestep;
	for (int64_t i = 0; i < p_data->ncon; i++) {
		const mjContact &con = p_data->contact[i];
		if (con.geom[0] < 0 || con.geom[1] < 0) {
			// A spare touching a flex (D74): something MuJoCo resolves, whose impulse goes back to Godot.
			int g = con.geom[0] >= 0 ? con.geom[0] : con.geom[1];
			if (g >= 0 && (con.flex[0] >= 0 || con.flex[1] >= 0)) {
				for (StaticAccumulator &a : static_acc) {
					if (a.body == m->geom_bodyid[g]) {
						a.touched = true;
						a.touched_flex = true;
					}
				}
			}
			continue;
		}
		int b0 = m->geom_bodyid[con.geom[0]], b1 = m->geom_bodyid[con.geom[1]];
		for (StaticAccumulator &a : static_acc) {
			int sb = a.body;
			if (sb != b0 && sb != b1) {
				continue;
			}
			int other = sb == b0 ? b1 : b0;
			if (other != static_body || static_body < 0) {
				a.touched = true; // a MuJoCo body or static geom: there's something to send back
				break;
			}
			mjtNum f[6], fw[3], imp[3], mom[3];
			mj_contactForce(m, p_data, (int)i, f);
			mju_mulMatTVec3(fw, con.frame, f); // on geom[1], world frame
			double sign = (b1 == sb) ? 1.0 : -1.0;
			for (int k = 0; k < 3; k++) {
				imp[k] = sign * fw[k] * dt;
			}
			mju_cross(mom, con.pos, imp);
			mju_addTo3(a.Js, imp);
			mju_addTo3(a.Ls, mom);
			break;
		}
	}
}

// Folds the step's accumulated static impulses into the coupled bodies still there (main thread,
// stepping finished).
void MujocoWorldState::_fold_static_impulses() {
	for (const StaticAccumulator &a : static_acc) {
		for (Coupled &c : coupled) {
			if (c.node == a.node && couple_slots[c.slot].body == a.body) {
				mju_addTo3(c.Js, a.Js);
				mju_addTo3(c.Ls, a.Ls);
				c.touched = c.touched || a.touched;
				c.touched_flex = c.touched_flex || a.touched_flex;
				break;
			}
		}
	}
	static_acc.clear();
}

// Before a step: couple Godot rigid bodies that came near MuJoCo bodies, and start every coupled
// spare from its Godot body's current state.
void MujocoWorldState::_couple_begin(mjData *p_data) {
	if (settings.coupling != 1 || couple_slots.empty() || !m || !p_data) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	double tick = 1.0 / (double)Engine::get_singleton()->get_physics_ticks_per_second();
	std::vector<BodySphere> spheres;
	bool have_spheres = false;
	for (size_t i = 0; i < mirrors.size(); i++) {
		Mirror &mi = mirrors[i];
		RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(mi.node));
		if (!rb || rb->is_freeze_enabled() || _coupled_index(mi.node) >= 0) {
			continue;
		}
		if (!have_spheres) {
			mujoco_body_spheres(m, p_data, bindings, spheres);
			have_spheres = true;
		}
		double radius = 0;
		for (size_t k = 0; k < mi.geoms.size(); k++) {
			radius = MAX(radius, (double)m->geom_rbound[mi.geoms[k]] + (k < mi.parts.size() ? mju_norm3(mi.parts[k].local.pos) : 0.0));
		}
		double margin = 0.05 + 2.0 * mju_norm3(mi.lin) * tick;
		if (near_any(spheres, vec_from_mj(mi.pos), radius + margin)) {
			_couple(i);
		}
	}
	for (Coupled &c : coupled) {
		PhysicsDirectBodyState3D *st = ps->body_get_direct_state(c.rid);
		GodotBodyState g;
		if (!st || !read_godot_body(st, g)) {
			c.started = false;
			continue;
		}
		const CoupleSlot &s = couple_slots[c.slot];
		mjtNum *qpos = p_data->qpos + s.qpos;
		mjtNum *qvel = p_data->qvel + s.dof;
		write_slot_state(qpos, qvel, g);
		mjtNum com[3], vcom[3], w[3], Iw[9], P[3];
		slot_dynamics(m, p_data, qpos, qvel, s.body, com, vcom, w, Iw);
		mju_copy3(c.v0, vcom);
		mju_copy3(c.c0, com);
		mju_copy3(c.w0, w);
		mju_zero3(c.Js);
		mju_zero3(c.Ls);
		c.touched = false;
		c.touched_flex = false;
		momentum(c.mass, com, vcom, Iw, w, P, c.L0); // about the world origin
		c.started = true;
	}
	static_acc.clear();
	for (const Coupled &c : coupled) {
		StaticAccumulator a;
		a.node = c.node;
		a.body = couple_slots[c.slot].body;
		static_acc.push_back(a);
	}
}

// After a step: the spares' momentum changes (contacts with MuJoCo bodies only) go back to their
// Godot bodies as impulses, before Godot's physics step. Bodies that moved away are uncoupled.
void MujocoWorldState::_couple_end(mjData *p_data, int p_substeps) {
	last_coupling_impulse = Vector3();
	_fold_static_impulses();
	if (coupled.empty() || !m || !p_data) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	std::vector<BodySphere> spheres;
	mujoco_body_spheres(m, p_data, bindings, spheres);
	for (int i = (int)coupled.size() - 1; i >= 0; i--) {
		Coupled &c = coupled[i];
		RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(c.node));
		if (!rb || !rb->is_inside_tree() || rb->is_freeze_enabled() || settings.coupling != 1) {
			_uncouple(i);
			continue;
		}
		const CoupleSlot &s = couple_slots[c.slot];
		if (c.started) {
			// The spare's change of momentum over the step, less gravity's (Godot applies its own):
			// linear J, and angular about the world origin dL.
			double T = p_substeps * m->opt.timestep;
			mjtNum com[3], vcom[3], w[3], Iw[9], P1[3], L1[3], J[3], dL[3], G[3], cm[3], Lg[3];
			slot_dynamics(m, p_data, p_data->qpos + s.qpos, p_data->qvel + s.dof, s.body, com, vcom, w, Iw);
			momentum(c.mass, com, vcom, Iw, w, P1, L1);
			for (int k = 0; k < 3; k++) {
				G[k] = c.mass * c.gravity_scale * m->opt.gravity[k] * T;
				cm[k] = 0.5 * (c.c0[k] + com[k]);
			}
			mju_cross(Lg, cm, G);
			for (int k = 0; k < 3; k++) {
				J[k] = c.mass * (vcom[k] - c.v0[k]) - G[k] - c.Js[k];
				dL[k] = L1[k] - c.L0[k] - Lg[k] - c.Ls[k];
			}
			// Only when the spare touched something MuJoCo resolves for it: a body merely resting on
			// the floor near a robot is left entirely to Godot (moving it every tick would disturb
			// Godot's contact with the floor; D61).
			if (c.touched && (mju_norm3(J) > 1e-12 || mju_norm3(dL) > 1e-12)) {
				PhysicsDirectBodyState3D *st = ps->body_get_direct_state(c.rid);
				// Where the body will be when Godot applies the impulses: unthreaded, placed so that
				// Godot's step ends where MuJoCo's spare did (the contact's compression, its stored
				// elastic energy, carries into the next tick); threaded, where Godot has it now.
				mjtNum cnew[3], Inew[9];
				mju_copy3(cnew, c.c0);
				mju_copy(Inew, Iw, 9);
				bool placed_threaded = false;
				mjtNum Lb[3] = { 0, 0, 0 }, v_cur[3] = { 0, 0, 0 }, w_cur[3] = { 0, 0, 0 };
				if (!d_back) {
					// Godot's step (16.7 ms at 60 Hz), not MuJoCo's (8 or 9 substeps of 2 ms), so that
					// Godot's integration lands the body on the spare's end pose exactly.
					double Tg = last_tick_delta > 0 ? last_tick_delta : T;
					Frame end;
					mju_copy3(end.pos, p_data->qpos + s.qpos);
					mju_copy4(end.quat, p_data->qpos + s.qpos + 3);
					Frame body = end.mul(c.P.inverse()); // the Godot body's origin pose at the end
					mjtNum wn = mju_norm3(w);
					if (wn * T > 1e-12) {
						mjtNum axis[3] = { w[0] / wn, w[1] / wn, w[2] / wn }, back[4], q[4], Rb[9], tmp[9];
						mju_axisAngle2Quat(back, axis, -wn * Tg);
						mju_mulQuat(q, back, body.quat);
						mju_normalize4(q);
						// The origin turns about the center of mass: keep the center of mass where it is.
						mjtNum off[3], off2[3], R0[9], R1[9];
						mju_quat2Mat(R0, body.quat);
						mju_quat2Mat(R1, q);
						mju_mulMatVec3(off, R0, c.P.pos);
						mju_mulMatVec3(off2, R1, c.P.pos);
						for (int k = 0; k < 3; k++) {
							body.pos[k] += off[k] - off2[k];
						}
						mju_copy4(body.quat, q);
						mju_quat2Mat(Rb, back);
						mju_mulMatMat(tmp, Rb, Iw, 3, 3, 3);
						mju_mulMatMatT(Inew, tmp, Rb, 3, 3, 3);
					}
					for (int k = 0; k < 3; k++) {
						body.pos[k] -= vcom[k] * Tg;
						cnew[k] = com[k] - vcom[k] * Tg;
					}
					ps->body_set_state(c.rid, PhysicsServer3D::BODY_STATE_TRANSFORM, xform_from_quat(body.pos, body.quat));
				} else if (st && !c.touched_flex) {
					vec_to_mj(st->get_transform().origin + st->get_center_of_mass(), cnew);
				} else if (st) {
					// Threaded, against a flex: the spare stepped while Godot stepped the body freely; both
					// now describe the same moment. Put the body where the spare ended, or the yielding
					// surface lets it run a tick deeper every tick (D74). Not done otherwise: it would
					// override Godot's own contacts of that tick (a body resting on a Godot floor).
					// Angular momentum about the origin before the move, kept (plus dL) through it: moving
					// a body changes c x p, which no impulse caused.
					GodotBodyState gb;
					if (read_godot_body(st, gb)) {
						mjtNum cb[3], Pb[3];
						mju_add3(cb, gb.f.pos, gb.off);
						momentum(gb.mass, cb, gb.v_com, gb.Iw, gb.w, Pb, Lb);
						mju_copy3(v_cur, gb.v_com);
						mju_copy3(w_cur, gb.w);
						placed_threaded = true;
					}
					Frame end;
					mju_copy3(end.pos, p_data->qpos + s.qpos);
					mju_copy4(end.quat, p_data->qpos + s.qpos + 3);
					Frame body = end.mul(c.P.inverse());
					ps->body_set_state(c.rid, PhysicsServer3D::BODY_STATE_TRANSFORM, xform_from_quat(body.pos, body.quat));
					mju_copy3(cnew, com);
				}
				// Torque impulse from the body's state where it's applied, so Godot's angular momentum
				// becomes exactly L0 + dL: T = L0 + dL - Inew w0 - cnew x (m v0 + J).
				mjtNum target[3], Iw0[3], p_after[3], cxp[3], Timp[3];
				mju_mulMatVec3(Iw0, Inew, c.w0);
				for (int k = 0; k < 3; k++) {
					target[k] = c.L0[k] + dL[k];
					p_after[k] = c.mass * c.v0[k] + J[k];
				}
				if (!d_back) {
					mju_cross(cxp, cnew, p_after);
					for (int k = 0; k < 3; k++) {
						Timp[k] = target[k] - Iw0[k] - cxp[k];
					}
				} else if (placed_threaded) {
					// Threaded, moved to the spare's end: L becomes Lb + dL with the body's own velocities.
					mjtNum Iwc[3], pc[3];
					mju_mulMatVec3(Iwc, Inew, w_cur);
					for (int k = 0; k < 3; k++) {
						pc[k] = c.mass * v_cur[k] + J[k];
					}
					mju_cross(cxp, cnew, pc);
					for (int k = 0; k < 3; k++) {
						Timp[k] = Lb[k] + dL[k] - Iwc[k] - cxp[k];
					}
				} else {
					// Threaded: Godot has stepped since; apply the change, about where J lands.
					mju_cross(cxp, cnew, J);
					for (int k = 0; k < 3; k++) {
						Timp[k] = dL[k] - cxp[k];
					}
				}
				ps->body_apply_central_impulse(c.rid, vec_from_mj(J));
				ps->body_apply_torque_impulse(c.rid, vec_from_mj(Timp));
				last_coupling_impulse += vec_from_mj(J);
			}
			c.started = false;
		}
		Transform3D T = ps->body_get_state(c.rid, PhysicsServer3D::BODY_STATE_TRANSFORM);
		Vector3 v = ps->body_get_state(c.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY);
		double tick = 1.0 / (double)Engine::get_singleton()->get_physics_ticks_per_second();
		bool near = near_any(spheres, T.origin, c.radius + 0.1 + 2.0 * v.length() * tick);
		c.far_ticks = near ? 0 : c.far_ticks + 1;
		if (c.far_ticks > 10) {
			_uncouple(i);
		}
	}
}

} // namespace godot_mujoco
