// Mirrors and the mirror pool (SPEC §7.3).
//
// Bodies present when the world compiles get exact mirrors compiled in (mujoco_static.cpp). Bodies
// that appear later take spare mocap bodies from a pool compiled into the world, one per shape, so
// spawning or freeing Godot bodies never recompiles (a recompile costs ~50 ms per robot).
#include "mujoco_overrides.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/animatable_body3d.hpp>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/capsule_shape3d.hpp>
#include <godot_cpp/classes/character_body3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/physics_material.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>

namespace godot_mujoco {

static const mjtNum PARK_POS[3] = { 0, -10000, 0 };

static bool is_mirror_type(Node *n) {
	return Object::cast_to<AnimatableBody3D>(n) || Object::cast_to<CharacterBody3D>(n) || Object::cast_to<RigidBody3D>(n);
}

static int pool_type(const String &p_name) {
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

void MujocoWorldState::_add_pool_spares(mjSpec *p_spec) {
	mirror_slots.clear();
	mjsBody *world = mjs_findBody(p_spec, "world");
	Array types = settings.mirror_pool.keys();
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		int type = pool_type(type_name);
		int count = settings.mirror_pool[type_name];
		if (type < 0) {
			UtilityFunctions::push_warning("MuJoCo: mirror_pool: unknown shape type '" + type_name + "' (box, sphere, capsule, cylinder).");
			continue;
		}
		for (int i = 0; i < count; i++) {
			mjsBody *b = mjs_addBody(world, nullptr);
			b->mocap = 1;
			String name = vformat("__pool/mirror/%s/%d", type_name, i);
			mjs_setName(b->element, name.utf8().get_data());
			mju_copy3(b->pos, PARK_POS);
			mjsGeom *g = mjs_addGeom(b, nullptr);
			mjs_setName(g->element, (name + "/geom").utf8().get_data());
			g->type = (mjtGeom)type;
			g->size[0] = g->size[1] = g->size[2] = 0.05;
			g->contype = 0; // parked: no collisions
			g->conaffinity = 0;
			g->group = 5;
			g->mass = 1; // mocap bodies don't use mass; avoids inertia warnings
			PoolSlot slot;
			slot.type = type;
			mirror_slots.push_back(slot);
		}
	}
}

void MujocoWorldState::_bind_pool_spares() {
	int index = 0;
	Array types = settings.mirror_pool.keys();
	for (int t = 0; t < types.size(); t++) {
		String type_name = types[t];
		if (pool_type(type_name) < 0) {
			continue;
		}
		int count = settings.mirror_pool[type_name];
		for (int i = 0; i < count && index < (int)mirror_slots.size(); i++, index++) {
			String name = vformat("__pool/mirror/%s/%d", type_name, i);
			PoolSlot &slot = mirror_slots[index];
			slot.body = mj_name2id(m, mjOBJ_BODY, name.utf8().get_data());
			slot.mocap = slot.body >= 0 ? m->body_mocapid[slot.body] : -1;
			slot.geom = slot.body >= 0 ? m->body_geomadr[slot.body] : -1;
			slot.used = false;
			if (slot.mocap >= 0) {
				mju_copy3(d->mocap_pos + 3 * slot.mocap, PARK_POS);
			}
		}
	}
}

int MujocoWorldState::_mirror_index(ObjectID p_node) const {
	for (size_t i = 0; i < mirrors.size(); i++) {
		if (mirrors[i].node == p_node) {
			return (int)i;
		}
	}
	return -1;
}

void MujocoWorldState::mirror_node_added(Node *p_node) {
	if (Engine::get_singleton()->is_editor_hint()) {
		mark_dirty("mirrored body changed"); // the editor recompiles (debounced) instead
		return;
	}
	ObjectID id(p_node->get_instance_id());
	if (std::find(pending_mirrors.begin(), pending_mirrors.end(), id) == pending_mirrors.end()) {
		pending_mirrors.push_back(id); // its shapes enter the tree after it; handled at the next tick
	}
}

void MujocoWorldState::mirror_node_removed(Node *p_node) {
	ObjectID id(p_node->get_instance_id());
	pending_mirrors.erase(std::remove(pending_mirrors.begin(), pending_mirrors.end(), id), pending_mirrors.end());
	int i = _mirror_index(id);
	if (i >= 0) {
		_release_mirror(i);
	}
	int a = _adopted_index(id);
	if (a >= 0) {
		_release_index(a, false); // freed while adopted: just free its spare
	}
}

void MujocoWorldState::_release_mirror(size_t p_index) {
	wait_for_model_write(); // a body can be freed while the worker steps (threaded stepping)
	int coupled_index = _coupled_index(mirrors[p_index].node);
	if (coupled_index >= 0) {
		_uncouple(coupled_index);
	}
	Mirror &mi = mirrors[p_index];
	if (m && d) {
		for (int g : mi.geoms) {
			m->geom_contype[g] = 0;
			m->geom_conaffinity[g] = 0;
			if (g < (int)geom_static.size()) {
				geom_static[g] = ObjectID();
			}
		}
		for (int g : mi.geoms) {
			refresh_body_collision(m, m->geom_bodyid[g]);
		}
		for (MirrorPart &part : mi.parts) {
			mju_copy3(d->mocap_pos + 3 * part.mocap, PARK_POS);
			if (part.slot >= 0) {
				mirror_slots[part.slot].used = false;
			}
		}
	}
	mirrors.erase(mirrors.begin() + p_index);
}

void MujocoWorldState::_process_pending_mirrors() {
	if (pending_mirrors.empty() || !m || !d) {
		return;
	}
	std::vector<ObjectID> list;
	list.swap(pending_mirrors);
	for (ObjectID id : list) {
		CollisionObject3D *co = Object::cast_to<CollisionObject3D>(ObjectDB::get_instance(id));
		int existing = _mirror_index(id);
		if (existing >= 0) {
			_release_mirror(existing); // changed: re-assign
		}
		if (!co || !co->is_inside_tree() || !is_mirror_type(co)) {
			continue;
		}
		Ref<World3D> w = co->get_viewport() ? co->get_viewport()->find_world_3d() : Ref<World3D>();
		if (w.is_null() || (uint64_t)w->get_instance_id() != world_id || !(co->get_collision_layer() & (uint32_t)settings.mirror_layers)) {
			continue;
		}
		if (!_assign_pool_mirror(co)) {
			if (!warned_pool_empty) {
				warned_pool_empty = true;
				UtilityFunctions::push_warning(vformat("MuJoCo: the mirror pool has no spare for '%s'; recompiling in the background to mirror it (raise mirror_pool to avoid this).", co->get_name()));
			}
			mark_dirty("mirror pool exhausted");
		}
	}
}

// One pool spare per shape: primitives map exactly, other convex shapes become their oriented
// bounding box (SPEC §7.3) until a background recompile compiles the body's exact shapes (D64).
bool MujocoWorldState::_assign_pool_mirror(CollisionObject3D *co) {
	Transform3D body_inv = co->get_global_transform().orthonormalized().affine_inverse();
	double friction = 1.0;
	if (RigidBody3D *rb = Object::cast_to<RigidBody3D>(co)) {
		if (rb->get_physics_material_override().is_valid()) {
			friction = rb->get_physics_material_override()->get_friction();
		}
	}
	Mirror mi;
	mi.node = ObjectID(co->get_instance_id());
	mi.rid = co->get_rid();
	mi.layer = co->get_collision_layer();
	mi.mask = co->get_collision_mask();
	const Basis z_to_y = Basis(Vector3(1, 0, 0), -Math::PI / 2.0);
	bool approximate = false; // a shape the pool can't represent exactly
	auto take = [&](int type) -> int {
		for (size_t i = 0; i < mirror_slots.size(); i++) {
			if (!mirror_slots[i].used && mirror_slots[i].type == type && mirror_slots[i].mocap >= 0) {
				mirror_slots[i].used = true;
				return (int)i;
			}
		}
		return -1;
	};
	auto undo = [&]() {
		for (MirrorPart &p : mi.parts) {
			mirror_slots[p.slot].used = false;
		}
	};
	for (int c = 0; c < co->get_child_count(); c++) {
		CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(co->get_child(c));
		if (!cs || cs->is_disabled() || cs->get_shape().is_null()) {
			continue;
		}
		mi.shape_count++;
		Ref<Shape3D> shape = cs->get_shape();
		Transform3D t = body_inv * cs->get_global_transform();
		Vector3 s = t.basis.get_scale();
		bool uniform = Math::abs(s.x - s.y) <= 1e-4 * Math::abs(s.x) && Math::abs(s.x - s.z) <= 1e-4 * Math::abs(s.x);
		Basis rot = t.basis.orthonormalized();
		int type = -1;
		mjtNum size[3] = { 0, 0, 0 };
		Transform3D local(rot, t.origin);
		if (BoxShape3D *box = Object::cast_to<BoxShape3D>(shape.ptr()); box && uniform) {
			type = mjGEOM_BOX;
			Vector3 h = box->get_size() * 0.5f * s.x;
			size[0] = h.x;
			size[1] = h.y;
			size[2] = h.z;
		} else if (SphereShape3D *sp = Object::cast_to<SphereShape3D>(shape.ptr()); sp && uniform) {
			type = mjGEOM_SPHERE;
			size[0] = sp->get_radius() * s.x;
		} else if (CapsuleShape3D *cap = Object::cast_to<CapsuleShape3D>(shape.ptr()); cap && uniform) {
			type = mjGEOM_CAPSULE;
			size[0] = cap->get_radius() * s.x;
			size[1] = MAX(0.0, cap->get_height() * 0.5 - cap->get_radius()) * s.x;
			local.basis = local.basis * z_to_y;
		} else if (CylinderShape3D *cyl = Object::cast_to<CylinderShape3D>(shape.ptr()); cyl && uniform) {
			type = mjGEOM_CYLINDER;
			size[0] = cyl->get_radius() * s.x;
			size[1] = cyl->get_height() * 0.5 * s.x;
			local.basis = local.basis * z_to_y;
		} else {
			// Any other shape (convex, non-uniformly scaled): its bounding box in the shape's frame.
			PackedVector3Array pts;
			if (ConvexPolygonShape3D *cv = Object::cast_to<ConvexPolygonShape3D>(shape.ptr())) {
				pts = cv->get_points();
			} else if (BoxShape3D *box2 = Object::cast_to<BoxShape3D>(shape.ptr())) {
				Vector3 h = box2->get_size() * 0.5f;
				for (int k = 0; k < 8; k++) {
					pts.push_back(Vector3(k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z));
				}
			} else {
				approximate = true;
				continue; // spheres etc. with non-uniform scale, concave shapes: not mirrored until the recompile
			}
			approximate = true;
			AABB box_bounds;
			for (int k = 0; k < pts.size(); k++) {
				Vector3 p = Basis().scaled(s).xform(pts[k]);
				box_bounds = k == 0 ? AABB(p, Vector3()) : box_bounds.expand(p);
			}
			type = mjGEOM_BOX;
			Vector3 h = box_bounds.size * 0.5f;
			size[0] = MAX((double)h.x, 1e-3);
			size[1] = MAX((double)h.y, 1e-3);
			size[2] = MAX((double)h.z, 1e-3);
			local.origin = t.origin + rot.xform(box_bounds.get_center());
		}
		int slot = take(type);
		if (slot < 0) {
			undo();
			return false;
		}
		const PoolSlot &ps = mirror_slots[slot];
		mju_copy3(m->geom_size + 3 * ps.geom, size);
		update_geom_bounds(m, ps.geom);
		m->geom_contype[ps.geom] = (int)mi.layer;
		m->geom_conaffinity[ps.geom] = (int)mi.mask;
		m->geom_friction[3 * ps.geom] = friction;
		refresh_body_collision(m, ps.body);
		if (ps.geom < (int)geom_static.size()) {
			geom_static[ps.geom] = mi.node; // contacts report the Godot node
		}
		MirrorPart part;
		part.mocap = ps.mocap;
		part.slot = slot;
		part.local = Frame::from_transform(local);
		mi.parts.push_back(part);
		mi.geoms.push_back(ps.geom);
	}
	if (approximate) {
		// The next compile (in the background) mirrors the body with its exact shapes, convex meshes and
		// triangle meshes included, the way bodies present at compile time are.
		mark_dirty("exact shapes for a mirrored body");
	}
	if (mi.parts.empty()) {
		return true; // nothing representable from the pool
	}
	mirrors.push_back(mi);
	pool_assignments++;
	// Place it right away, so it's in position for this tick's substeps.
	_read_mirrors();
	_place_mirrors(d, 0.0);
	return true;
}

// Mirror poses come from the end of Godot's previous physics step, which is the start of this tick,
// and are extrapolated with the body's velocities to each substep, so mirrors don't trail by a tick
// (SPEC §7.1 point 4).
void MujocoWorldState::_read_mirrors() {
	if (mirrors.empty()) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (Mirror &mi : mirrors) {
		if (!mi.rid.is_valid()) {
			continue;
		}
		Transform3D t = ps->body_get_state(mi.rid, PhysicsServer3D::BODY_STATE_TRANSFORM);
		Vector3 lin = ps->body_get_state(mi.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY);
		Vector3 ang = ps->body_get_state(mi.rid, PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY);
		Frame f = Frame::from_transform(t);
		mju_copy3(mi.pos, f.pos);
		mju_copy4(mi.quat, f.quat);
		vec_to_mj(lin, mi.lin);
		vec_to_mj(ang, mi.ang);
	}
}

void MujocoWorldState::_place_mirrors(mjData *dd, double p_dt) {
	for (Mirror &mi : mirrors) {
		Frame body;
		for (int k = 0; k < 3; k++) {
			body.pos[k] = mi.pos[k] + mi.lin[k] * p_dt;
		}
		mjtNum w = mju_norm3(mi.ang);
		if (w * p_dt > 1e-12) {
			mjtNum axis[3] = { mi.ang[0] / w, mi.ang[1] / w, mi.ang[2] / w };
			mjtNum dq[4];
			mju_axisAngle2Quat(dq, axis, w * p_dt);
			mju_mulQuat(body.quat, dq, mi.quat); // world-frame angular velocity
			mju_normalize4(body.quat);
		} else {
			mju_copy4(body.quat, mi.quat);
		}
		for (const MirrorPart &part : mi.parts) {
			Frame f = part.slot < 0 ? body : body.mul(part.local);
			mju_copy3(dd->mocap_pos + 3 * part.mocap, f.pos);
			mju_copy4(dd->mocap_quat + 4 * part.mocap, f.quat);
		}
	}
}

// ---------------------------------------------------------------------------------------------
// Server: tree signals

MujocoWorldState *MujocoServer::_world_of(Node *p_node) {
	Node3D *n3 = Object::cast_to<Node3D>(p_node);
	if (!n3 || !n3->is_inside_tree() || !n3->get_viewport()) {
		return nullptr;
	}
	// The viewport's world: during node_added a body may not have entered its world yet.
	Ref<World3D> w = n3->get_viewport()->find_world_3d();
	return w.is_valid() ? get_world((uint64_t)w->get_instance_id(), false) : nullptr;
}

static Node *shape_owner_body(Node *p_node) {
	if (Object::cast_to<CollisionShape3D>(p_node)) {
		return p_node->get_parent();
	}
	return p_node;
}

void MujocoServer::_on_node_added(Node *p_node) {
	Node *body = shape_owner_body(p_node);
	if (!body) {
		return;
	}
	if (is_mirror_type(body)) {
		if (MujocoWorldState *w = _world_of(body)) {
			w->mirror_node_added(body);
		}
	} else if (Object::cast_to<StaticBody3D>(body)) {
		_on_static_shape_changed();
	}
}

void MujocoServer::_on_node_removed(Node *p_node) {
	Node *body = shape_owner_body(p_node);
	if (!body) {
		return;
	}
	if (is_mirror_type(body)) {
		if (MujocoWorldState *w = _world_of(body)) {
			if (body == p_node) {
				w->mirror_node_removed(body);
			} else {
				w->mirror_node_added(body); // one of its shapes left: re-assign
			}
		}
	} else if (Object::cast_to<StaticBody3D>(body)) {
		_on_static_shape_changed();
	}
}

} // namespace godot_mujoco
