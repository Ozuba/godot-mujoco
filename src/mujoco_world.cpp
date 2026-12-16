#include "mujoco_world.h"

#include "mujoco_model_3d.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/immediate_mesh.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot_mujoco {

MujocoWorld::MujocoWorld() {
	values = WorldSettings::from_project_settings();
	values.custom_gravity = false;
	values.paused = false;
}

MujocoWorldState *MujocoWorld::_state() const {
	if (registered_world == 0 || duplicate) {
		return nullptr;
	}
	return MujocoServer::get_singleton()->get_world(registered_world, false);
}

void MujocoWorld::_changed(bool p_recompile) {
	if (MujocoWorldState *s = _state()) {
		s->settings_changed(p_recompile);
	}
}

void MujocoWorld::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			Viewport *vp = get_viewport();
			ERR_FAIL_NULL(vp);
			Ref<World3D> w = vp->find_world_3d();
			ERR_FAIL_COND(w.is_null());
			MujocoServer *server = MujocoServer::get_singleton();
			server->connect_tree(get_tree());
			registered_world = (uint64_t)w->get_instance_id();
			MujocoWorldState *state = server->get_world(registered_world, true);
			if (state->world_node && state->world_node != this) {
				duplicate = true;
				ERR_PRINT(vformat("A World3D can have at most one MujocoWorld; '%s' is ignored (SPEC section 5.5).", get_name()));
				update_configuration_warnings();
				return;
			}
			duplicate = false;
			state->world_node = this;
			state->mark_dirty("MujocoWorld added");
		} break;
		case NOTIFICATION_EXIT_TREE: {
			if (debug_mesh) {
				debug_mesh->queue_free();
				debug_mesh = nullptr;
			}
			if (MujocoWorldState *state = _state()) {
				if (state->world_node == this) {
					state->world_node = nullptr;
					state->mark_dirty("MujocoWorld removed");
				}
				MujocoServer::get_singleton()->release_world_if_empty(registered_world);
			}
			registered_world = 0;
			duplicate = false;
		} break;
	}
}

MujocoModel3D *MujocoWorld::get_options_source_instance() const {
	if (options_source.is_empty() || !is_inside_tree()) {
		return nullptr;
	}
	return Object::cast_to<MujocoModel3D>(get_node_or_null(options_source));
}

#define SETTER(m_name, m_type, m_field, m_recompile) \
	void MujocoWorld::set_##m_name(m_type p_v) {     \
		values.m_field = p_v;                         \
		_changed(m_recompile);                        \
	}
SETTER(timestep, double, timestep, false)
SETTER(integrator, int, integrator, false)
SETTER(solver, int, solver, false)
SETTER(iterations, int, iterations, false)
SETTER(tolerance, double, tolerance, false)
SETTER(cone, int, cone, false)
SETTER(impratio, double, impratio, false)
SETTER(custom_gravity, bool, custom_gravity, false)
SETTER(gravity, const Vector3 &, gravity, false)
SETTER(step_mode, int, step_mode, false)
SETTER(paused, bool, paused, false)
SETTER(arena_size, int64_t, arena_size, true)
SETTER(share_static_geometry, bool, share_static_geometry, true)
SETTER(share_layers, int64_t, share_layers, true)
SETTER(share_radius, double, share_radius, true)
SETTER(proxies, bool, proxies, true)
SETTER(mirror_layers, int64_t, mirror_layers, true)
SETTER(adoptable_layers, int64_t, adoptable_layers, false)
SETTER(adoption_pool, const Dictionary &, adoption_pool, true)
SETTER(release_speed, double, release_speed, false)
SETTER(release_ticks, int64_t, release_ticks, false)
SETTER(threaded, bool, threaded, false)
SETTER(coupling, int, coupling, true)
SETTER(coupling_pool, const Dictionary &, coupling_pool, true)

// Equalities between bodies of different instances (or a body and the world, with a null body),
// which a single MJCF can't express: a weld holds two bodies at a relative pose, a connect at a
// point. Added inactive; they take effect after the next recompile (in the background; the handle's
// is_valid() turns true), then activate() holds the bodies where they are (DECISIONS.md D60).
Ref<MujocoEquality> add_world_equality(MujocoWorldState *s, int p_type, const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b) {
	ERR_FAIL_NULL_V(s, Ref<MujocoEquality>());
	ERR_FAIL_COND_V_MSG(p_a.is_null() && p_b.is_null(), Ref<MujocoEquality>(), "MujocoWorld: an equality needs at least one body.");
	MujocoWorldState::WorldEquality we;
	we.type = p_type;
	if (p_a.is_valid()) {
		ERR_FAIL_NULL_V_MSG(p_a->get_instance(), Ref<MujocoEquality>(), "MujocoWorld: the first body's instance was freed.");
		we.inst_a = ObjectID(p_a->get_instance()->get_instance_id());
		we.body_a = p_a->get_name();
	}
	if (p_b.is_valid()) {
		ERR_FAIL_NULL_V_MSG(p_b->get_instance(), Ref<MujocoEquality>(), "MujocoWorld: the second body's instance was freed.");
		we.inst_b = ObjectID(p_b->get_instance()->get_instance_id());
		we.body_b = p_b->get_name();
	}
	we.name = vformat("__eq/%d", s->world_equality_counter++);
	s->world_equalities.push_back(we);
	s->mark_dirty("world equality added");
	Ref<MujocoEquality> h;
	h.instantiate();
	h->_setup_world(s->world_id, we.name);
	return h;
}

Ref<MujocoEquality> MujocoWorld::add_weld(const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b) {
	return add_world_equality(_state(), mjEQ_WELD, p_a, p_b);
}

Ref<MujocoEquality> MujocoWorld::add_connect(const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b) {
	return add_world_equality(_state(), mjEQ_CONNECT, p_a, p_b);
}

void MujocoWorld::remove_equality(const Ref<MujocoEquality> &p_equality) {
	remove_world_equality(_state(), p_equality);
}

void remove_world_equality(MujocoWorldState *s, const Ref<MujocoEquality> &p_equality) {
	ERR_FAIL_COND(!s || p_equality.is_null());
	auto &v = s->world_equalities;
	for (size_t i = 0; i < v.size(); i++) {
		if (v[i].name == p_equality->get_name()) {
			v.erase(v.begin() + i);
			s->mark_dirty("world equality removed");
			return;
		}
	}
}

bool MujocoWorld::adopt(Node *p_body) {
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL_V(s, false);
	return s->ensure_compiled(true) && s->adopt(p_body, true);
}

void MujocoWorld::release(Node *p_body) {
	if (MujocoWorldState *s = _state()) {
		s->release(p_body);
	}
}

Array MujocoWorld::get_adopted_bodies() const {
	MujocoWorldState *s = _state();
	return s ? s->get_adopted_bodies() : Array();
}

Dictionary MujocoWorld::get_last_handover() const {
	MujocoWorldState *s = _state();
	return s ? s->last_handover : Dictionary();
}
SETTER(mirror_pool, const Dictionary &, mirror_pool, true)
SETTER(background_recompile, bool, background_recompile, false)

Array MujocoWorld::get_contact_pairs() const {
	MujocoWorldState *s = _state();
	return s ? s->get_contact_pairs() : Array();
}

Dictionary MujocoWorld::cast_ray(const Vector3 &p_from, const Vector3 &p_to, bool p_include_static, const Ref<MujocoBody> &p_exclude, int p_groups) {
	MujocoWorldState *s = _state();
	return s ? s->cast_ray(p_from, p_to, p_include_static, p_exclude, p_groups) : Dictionary();
}

void MujocoWorld::set_debug_draw(int p_flags) {
	debug_draw = p_flags;
	if (MujocoWorldState *s = _state()) {
		s->update_debug_draw();
	}
}

// An internal, unsaved MeshInstance3D drawing in the world's coordinates.
MeshInstance3D *MujocoWorld::_debug_mesh_instance(bool p_create) {
	if (!debug_mesh && p_create && is_inside_tree()) {
		debug_mesh = memnew(MeshInstance3D);
		debug_mesh->set_name("_MujocoDebugDraw");
		Ref<ImmediateMesh> mesh;
		mesh.instantiate();
		debug_mesh->set_mesh(mesh);
		Ref<StandardMaterial3D> mat;
		mat.instantiate();
		mat->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
		mat->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
		mat->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, true);
		mat->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
		debug_mesh->set_material_override(mat);
		debug_mesh->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
		add_child(debug_mesh, false, INTERNAL_MODE_BACK);
	}
	return debug_mesh;
}

void MujocoWorld::set_options_source(const NodePath &p_path) {
	options_source = p_path;
	_changed(false);
}

void MujocoWorld::step(int p_substeps) {
	ERR_FAIL_COND_MSG(Engine::get_singleton()->is_editor_hint(), "MujocoWorld.step() only runs at runtime.");
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL(s);
	ERR_FAIL_COND_MSG(values.step_mode != STEP_MODE_MANUAL, "MujocoWorld.step() needs step_mode = MANUAL (SPEC section 7.7).");
	s->manual_step(p_substeps);
}

double MujocoWorld::get_sim_time() const {
	MujocoWorldState *s = _state();
	return s ? s->get_sim_time() : 0.0;
}

Dictionary MujocoWorld::get_stats() const {
	MujocoWorldState *s = _state();
	return s ? s->get_stats() : Dictionary();
}

Error MujocoWorld::save_mjcf(const String &p_path) {
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL_V(s, ERR_UNCONFIGURED);
	return s->save_mjcf(p_path);
}

PackedByteArray MujocoWorld::save_state() {
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL_V(s, PackedByteArray());
	return s->save_state();
}

Error MujocoWorld::load_state(const PackedByteArray &p_state) {
	ERR_FAIL_COND_V_MSG(Engine::get_singleton()->is_editor_hint(), ERR_UNAVAILABLE, "MujocoWorld.load_state() only runs at runtime.");
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL_V(s, ERR_UNCONFIGURED);
	return s->load_state(p_state);
}

void MujocoWorld::reset() {
	ERR_FAIL_COND_MSG(Engine::get_singleton()->is_editor_hint(), "MujocoWorld.reset() only runs at runtime.");
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL(s);
	if (!s->ensure_compiled()) {
		return;
	}
	s->resume();
	for (InstanceBinding &b : s->bindings) {
		if (b.node) {
			b.node->reset();
		}
	}
}

bool MujocoWorld::is_halted() const {
	MujocoWorldState *s = _state();
	return s && s->halted;
}

String MujocoWorld::get_last_simulation_error() const {
	MujocoWorldState *s = _state();
	return s ? s->last_simulation_error : String();
}

int64_t MujocoWorld::get_warning_count(Warning p_warning) const {
	MujocoWorldState *s = _state();
	ERR_FAIL_INDEX_V((int)p_warning, mjNWARNING, 0);
	return s ? s->warnings_total[p_warning] : 0;
}

PackedStringArray MujocoWorld::_get_configuration_warnings() const {
	PackedStringArray w;
	if (duplicate) {
		w.push_back("Another MujocoWorld already exists in this World3D; this one is ignored.");
	}
	return w;
}

void MujocoWorld::_bind_methods() {
#define BIND_PROP(m_name, m_variant, m_hint, m_hint_string)                                                 \
	ClassDB::bind_method(D_METHOD("set_" #m_name, "value"), &MujocoWorld::set_##m_name);                    \
	ClassDB::bind_method(D_METHOD("get_" #m_name), &MujocoWorld::get_##m_name);                             \
	ADD_PROPERTY(PropertyInfo(Variant::m_variant, #m_name, m_hint, m_hint_string), "set_" #m_name, "get_" #m_name);

	BIND_PROP(timestep, FLOAT, PROPERTY_HINT_RANGE, "0.0001,0.1,0.0001,or_greater,suffix:s")
	BIND_PROP(integrator, INT, PROPERTY_HINT_ENUM, "Euler,RK4,Implicit,ImplicitFast")
	BIND_PROP(solver, INT, PROPERTY_HINT_ENUM, "PGS,CG,Newton")
	BIND_PROP(iterations, INT, PROPERTY_HINT_RANGE, "1,1000,1,or_greater")
	BIND_PROP(tolerance, FLOAT, PROPERTY_HINT_NONE, "")
	BIND_PROP(cone, INT, PROPERTY_HINT_ENUM, "Pyramidal,Elliptic")
	BIND_PROP(impratio, FLOAT, PROPERTY_HINT_RANGE, "1,1000,0.01,or_greater")
	BIND_PROP(custom_gravity, BOOL, PROPERTY_HINT_NONE, "")
	BIND_PROP(gravity, VECTOR3, PROPERTY_HINT_NONE, "suffix:m/s²")
	BIND_PROP(step_mode, INT, PROPERTY_HINT_ENUM, "Physics Tick,Manual")
	BIND_PROP(paused, BOOL, PROPERTY_HINT_NONE, "")
	BIND_PROP(arena_size, INT, PROPERTY_HINT_RANGE, "0,1073741824,1,or_greater,suffix:B")
	ADD_GROUP("Godot physics", "");
	BIND_PROP(share_static_geometry, BOOL, PROPERTY_HINT_NONE, "")
	BIND_PROP(share_layers, INT, PROPERTY_HINT_LAYERS_3D_PHYSICS, "")
	BIND_PROP(share_radius, FLOAT, PROPERTY_HINT_RANGE, "0,1000,0.01,or_greater,suffix:m")
	BIND_PROP(proxies, BOOL, PROPERTY_HINT_NONE, "")
	BIND_PROP(mirror_layers, INT, PROPERTY_HINT_LAYERS_3D_PHYSICS, "")
	BIND_PROP(adoptable_layers, INT, PROPERTY_HINT_LAYERS_3D_PHYSICS, "")
	BIND_PROP(adoption_pool, DICTIONARY, PROPERTY_HINT_NONE, "")
	BIND_PROP(release_speed, FLOAT, PROPERTY_HINT_RANGE, "0,10,0.001,or_greater,suffix:m/s")
	BIND_PROP(release_ticks, INT, PROPERTY_HINT_RANGE, "1,600,1,or_greater")
	BIND_PROP(threaded, BOOL, PROPERTY_HINT_NONE, "")
	BIND_PROP(coupling, INT, PROPERTY_HINT_ENUM, "Kinematic,Reaction")
	BIND_PROP(coupling_pool, DICTIONARY, PROPERTY_HINT_NONE, "")
	ClassDB::bind_method(D_METHOD("adopt", "body"), &MujocoWorld::adopt);
	ClassDB::bind_method(D_METHOD("add_weld", "body_a", "body_b"), &MujocoWorld::add_weld);
	ClassDB::bind_method(D_METHOD("add_connect", "body_a", "body_b"), &MujocoWorld::add_connect);
	ClassDB::bind_method(D_METHOD("remove_equality", "equality"), &MujocoWorld::remove_equality);
	ClassDB::bind_method(D_METHOD("release", "body"), &MujocoWorld::release);
	ClassDB::bind_method(D_METHOD("get_adopted_bodies"), &MujocoWorld::get_adopted_bodies);
	ClassDB::bind_method(D_METHOD("get_last_handover"), &MujocoWorld::get_last_handover);
	BIND_PROP(mirror_pool, DICTIONARY, PROPERTY_HINT_NONE, "")
	BIND_PROP(background_recompile, BOOL, PROPERTY_HINT_NONE, "")
	ClassDB::bind_method(D_METHOD("get_contact_pairs"), &MujocoWorld::get_contact_pairs);
	ClassDB::bind_method(D_METHOD("cast_ray", "from", "to", "include_static", "exclude", "groups"), &MujocoWorld::cast_ray, DEFVAL(true), DEFVAL(Ref<MujocoBody>()), DEFVAL(0x3f));
	ClassDB::bind_method(D_METHOD("set_debug_draw", "flags"), &MujocoWorld::set_debug_draw);
	ClassDB::bind_method(D_METHOD("get_debug_draw"), &MujocoWorld::get_debug_draw);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "debug_draw", PROPERTY_HINT_FLAGS, "Geoms,Collision Geoms,Contacts,Contact Forces,Centers of Mass,Joint Axes,Interaction Volumes,Adopted Bodies,Body Frames,Sites"), "set_debug_draw", "get_debug_draw");
	ClassDB::bind_method(D_METHOD("set_options_source", "path"), &MujocoWorld::set_options_source);
	ClassDB::bind_method(D_METHOD("get_options_source"), &MujocoWorld::get_options_source);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "options_source", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "MujocoModel3D"), "set_options_source", "get_options_source");

	ClassDB::bind_method(D_METHOD("step", "substeps"), &MujocoWorld::step, DEFVAL(-1));
	ClassDB::bind_method(D_METHOD("get_sim_time"), &MujocoWorld::get_sim_time);
	ClassDB::bind_method(D_METHOD("get_stats"), &MujocoWorld::get_stats);
	ClassDB::bind_method(D_METHOD("save_mjcf", "path"), &MujocoWorld::save_mjcf);
	ClassDB::bind_method(D_METHOD("save_state"), &MujocoWorld::save_state);
	ClassDB::bind_method(D_METHOD("load_state", "state"), &MujocoWorld::load_state);
	ClassDB::bind_method(D_METHOD("reset"), &MujocoWorld::reset);
	ClassDB::bind_method(D_METHOD("is_halted"), &MujocoWorld::is_halted);
	ClassDB::bind_method(D_METHOD("get_last_simulation_error"), &MujocoWorld::get_last_simulation_error);
	ClassDB::bind_method(D_METHOD("get_warning_count", "warning"), &MujocoWorld::get_warning_count);
	ADD_SIGNAL(MethodInfo("simulation_error", PropertyInfo(Variant::STRING, "message")));
	ADD_SIGNAL(MethodInfo("simulation_warning", PropertyInfo(Variant::INT, "warning", PROPERTY_HINT_ENUM, "Inertia,Contact Full,Constraint Full,Bad Qpos,Bad Qvel,Bad Qacc,Bad Ctrl", PROPERTY_USAGE_CLASS_IS_ENUM, "MujocoWorld.Warning"), PropertyInfo(Variant::INT, "count")));
	ADD_SIGNAL(MethodInfo("compiled"));
	ADD_SIGNAL(MethodInfo("compile_failed", PropertyInfo(Variant::STRING, "message")));
	ADD_SIGNAL(MethodInfo("stepped", PropertyInfo(Variant::FLOAT, "sim_time")));
	ADD_SIGNAL(MethodInfo("body_adopted", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, "RigidBody3D")));
	ADD_SIGNAL(MethodInfo("body_released", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, "RigidBody3D")));

	BIND_ENUM_CONSTANT(INTEGRATOR_EULER);
	BIND_ENUM_CONSTANT(INTEGRATOR_RK4);
	BIND_ENUM_CONSTANT(INTEGRATOR_IMPLICIT);
	BIND_ENUM_CONSTANT(INTEGRATOR_IMPLICITFAST);
	BIND_ENUM_CONSTANT(SOLVER_PGS);
	BIND_ENUM_CONSTANT(SOLVER_CG);
	BIND_ENUM_CONSTANT(SOLVER_NEWTON);
	BIND_ENUM_CONSTANT(CONE_PYRAMIDAL);
	BIND_ENUM_CONSTANT(CONE_ELLIPTIC);
	BIND_BITFIELD_FLAG(DEBUG_GEOMS);
	BIND_BITFIELD_FLAG(DEBUG_COLLISION_GEOMS);
	BIND_BITFIELD_FLAG(DEBUG_CONTACTS);
	BIND_BITFIELD_FLAG(DEBUG_CONTACT_FORCES);
	BIND_BITFIELD_FLAG(DEBUG_CENTERS_OF_MASS);
	BIND_BITFIELD_FLAG(DEBUG_JOINT_AXES);
	BIND_BITFIELD_FLAG(DEBUG_INTERACTION_VOLUMES);
	BIND_BITFIELD_FLAG(DEBUG_ADOPTED_BODIES);
	BIND_BITFIELD_FLAG(DEBUG_BODY_FRAMES);
	BIND_BITFIELD_FLAG(DEBUG_SITES);
	BIND_ENUM_CONSTANT(STEP_MODE_PHYSICS_TICK);
	BIND_ENUM_CONSTANT(STEP_MODE_MANUAL);
	BIND_ENUM_CONSTANT(WARNING_INERTIA);
	BIND_ENUM_CONSTANT(WARNING_CONTACT_FULL);
	BIND_ENUM_CONSTANT(WARNING_CONSTRAINT_FULL);
	BIND_ENUM_CONSTANT(WARNING_BAD_QPOS);
	BIND_ENUM_CONSTANT(WARNING_BAD_QVEL);
	BIND_ENUM_CONSTANT(WARNING_BAD_QACC);
	BIND_ENUM_CONSTANT(WARNING_BAD_CTRL);
}

} // namespace godot_mujoco
