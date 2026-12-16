#include "mujoco_world_state.h"

#include "mj_guard.h"

#include "mujoco_attachment_3d.h"
#include "mujoco_controller.h"
#include "mujoco_handles.h"
#include "mujoco_model_3d.h"
#include "mujoco_overrides.h"
#include "mujoco_world.h"

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/performance.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/classes/animatable_body3d.hpp>
#include <godot_cpp/classes/window.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <cmath>

namespace godot_mujoco {

// ---------------------------------------------------------------------------------------------
// Settings

static const char *S_TIMESTEP = "physics/mujoco/timestep";
static const char *S_INTEGRATOR = "physics/mujoco/integrator";
static const char *S_SOLVER = "physics/mujoco/solver";
static const char *S_ITERATIONS = "physics/mujoco/iterations";
static const char *S_TOLERANCE = "physics/mujoco/tolerance";
static const char *S_CONE = "physics/mujoco/cone";
static const char *S_IMPRATIO = "physics/mujoco/impratio";
static const char *S_STEP_MODE = "physics/mujoco/step_mode";
static const char *S_ARENA = "physics/mujoco/arena_size";
static const char *S_IMPORT_XML = "physics/mujoco/import_xml";
static const char *S_PACKAGE_ROOTS = "physics/mujoco/package_roots";
static const char *S_SHARE = "physics/mujoco/share_static_geometry";
static const char *S_SHARE_LAYERS = "physics/mujoco/share_layers";
static const char *S_SHARE_RADIUS = "physics/mujoco/share_radius";
static const char *S_PROXIES = "physics/mujoco/proxies";
static const char *S_MIRROR_LAYERS = "physics/mujoco/mirror_layers";
static const char *S_MIRROR_POOL = "physics/mujoco/mirror_pool";
static const char *S_BACKGROUND = "physics/mujoco/background_recompile";
static const char *S_ADOPTABLE = "physics/mujoco/adoptable_layers";
static const char *S_ADOPTION_POOL = "physics/mujoco/adoption_pool";
static const char *S_RELEASE_SPEED = "physics/mujoco/release_speed";
static const char *S_RELEASE_TICKS = "physics/mujoco/release_ticks";
static const char *S_THREADED = "physics/mujoco/threaded";
static const char *S_COUPLING = "physics/mujoco/coupling";
static const char *S_COUPLING_POOL = "physics/mujoco/coupling_pool";

static Dictionary default_coupling_pool() {
	Dictionary d;
	d["box"] = 4;
	d["sphere"] = 4;
	d["capsule"] = 2;
	d["cylinder"] = 2;
	return d;
}

static Dictionary default_adoption_pool() {
	Dictionary d;
	d["box"] = 8;
	d["sphere"] = 4;
	d["capsule"] = 4;
	d["cylinder"] = 4;
	return d;
}

static Dictionary default_mirror_pool() {
	Dictionary d;
	d["box"] = 16;
	d["sphere"] = 16;
	d["capsule"] = 8;
	d["cylinder"] = 8;
	return d;
}

static void add_setting(const String &p_name, const Variant &p_default, Variant::Type p_type,
		PropertyHint p_hint = PROPERTY_HINT_NONE, const String &p_hint_string = "") {
	ProjectSettings *ps = ProjectSettings::get_singleton();
	if (!ps->has_setting(p_name)) {
		ps->set_setting(p_name, p_default);
	}
	ps->set_initial_value(p_name, p_default);
	Dictionary info;
	info["name"] = p_name;
	info["type"] = p_type;
	info["hint"] = p_hint;
	info["hint_string"] = p_hint_string;
	ps->add_property_info(info);
}

void WorldSettings::register_project_settings() {
	add_setting(S_TIMESTEP, 0.002, Variant::FLOAT, PROPERTY_HINT_RANGE, "0.0001,0.1,0.0001,or_greater,suffix:s");
	add_setting(S_INTEGRATOR, mjINT_IMPLICITFAST, Variant::INT, PROPERTY_HINT_ENUM, "Euler,RK4,Implicit,ImplicitFast");
	add_setting(S_SOLVER, mjSOL_NEWTON, Variant::INT, PROPERTY_HINT_ENUM, "PGS,CG,Newton");
	add_setting(S_ITERATIONS, 100, Variant::INT, PROPERTY_HINT_RANGE, "1,1000,1,or_greater");
	add_setting(S_TOLERANCE, 1e-8, Variant::FLOAT, PROPERTY_HINT_NONE, "");
	add_setting(S_CONE, mjCONE_PYRAMIDAL, Variant::INT, PROPERTY_HINT_ENUM, "Pyramidal,Elliptic");
	add_setting(S_IMPRATIO, 1.0, Variant::FLOAT, PROPERTY_HINT_RANGE, "1,1000,0.01,or_greater");
	add_setting(S_STEP_MODE, 0, Variant::INT, PROPERTY_HINT_ENUM, "Physics Tick,Manual");
	add_setting(S_ARENA, 0, Variant::INT, PROPERTY_HINT_RANGE, "0,1073741824,1,or_greater,suffix:B");
	add_setting(S_IMPORT_XML, true, Variant::BOOL); // models ship as .xml (D77)
	add_setting(S_PACKAGE_ROOTS, PackedStringArray(), Variant::PACKED_STRING_ARRAY);
	add_setting(S_SHARE, true, Variant::BOOL);
	add_setting(S_SHARE_LAYERS, 1, Variant::INT, PROPERTY_HINT_LAYERS_3D_PHYSICS);
	add_setting(S_SHARE_RADIUS, 0.0, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,1000,0.01,or_greater,suffix:m");
	add_setting(S_PROXIES, true, Variant::BOOL);
	add_setting(S_MIRROR_LAYERS, 1, Variant::INT, PROPERTY_HINT_LAYERS_3D_PHYSICS);
	add_setting(S_MIRROR_POOL, default_mirror_pool(), Variant::DICTIONARY);
	add_setting(S_BACKGROUND, true, Variant::BOOL);
	add_setting(S_ADOPTABLE, 1, Variant::INT, PROPERTY_HINT_LAYERS_3D_PHYSICS);
	add_setting(S_ADOPTION_POOL, default_adoption_pool(), Variant::DICTIONARY);
	add_setting(S_RELEASE_SPEED, 0.05, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,10,0.001,or_greater,suffix:m/s");
	add_setting(S_RELEASE_TICKS, 30, Variant::INT, PROPERTY_HINT_RANGE, "1,600,1,or_greater");
	add_setting(S_THREADED, false, Variant::BOOL);
	add_setting(S_COUPLING, 1, Variant::INT, PROPERTY_HINT_ENUM, "Kinematic,Reaction");
	add_setting(S_COUPLING_POOL, default_coupling_pool(), Variant::DICTIONARY);
}

WorldSettings WorldSettings::from_project_settings() {
	ProjectSettings *ps = ProjectSettings::get_singleton();
	WorldSettings s;
	s.timestep = ps->get_setting(S_TIMESTEP, 0.002);
	s.integrator = ps->get_setting(S_INTEGRATOR, (int)mjINT_IMPLICITFAST);
	s.solver = ps->get_setting(S_SOLVER, (int)mjSOL_NEWTON);
	s.iterations = ps->get_setting(S_ITERATIONS, 100);
	s.tolerance = ps->get_setting(S_TOLERANCE, 1e-8);
	s.cone = ps->get_setting(S_CONE, (int)mjCONE_PYRAMIDAL);
	s.impratio = ps->get_setting(S_IMPRATIO, 1.0);
	s.step_mode = ps->get_setting(S_STEP_MODE, 0);
	s.arena_size = ps->get_setting(S_ARENA, 0);
	s.share_static_geometry = ps->get_setting(S_SHARE, true);
	s.share_layers = ps->get_setting(S_SHARE_LAYERS, 1);
	s.share_radius = ps->get_setting(S_SHARE_RADIUS, 0.0);
	s.proxies = ps->get_setting(S_PROXIES, true);
	s.mirror_layers = ps->get_setting(S_MIRROR_LAYERS, 1);
	s.mirror_pool = ps->get_setting(S_MIRROR_POOL, default_mirror_pool());
	s.background_recompile = ps->get_setting(S_BACKGROUND, true);
	s.adoptable_layers = ps->get_setting(S_ADOPTABLE, 1);
	s.adoption_pool = ps->get_setting(S_ADOPTION_POOL, default_adoption_pool());
	s.release_speed = ps->get_setting(S_RELEASE_SPEED, 0.05);
	s.release_ticks = ps->get_setting(S_RELEASE_TICKS, 30);
	s.threaded = ps->get_setting(S_THREADED, false);
	s.coupling = ps->get_setting(S_COUPLING, 1);
	s.coupling_pool = ps->get_setting(S_COUPLING_POOL, default_coupling_pool());
	double g = ps->get_setting("physics/3d/default_gravity", 9.8);
	Vector3 gv = ps->get_setting("physics/3d/default_gravity_vector", Vector3(0, -1, 0));
	s.gravity = gv * g;
	return s;
}

void WorldSettings::write_options(mjOption &o) const {
	o.timestep = timestep > 0 ? timestep : 0.002;
	o.integrator = integrator;
	o.solver = solver;
	o.iterations = iterations;
	o.tolerance = tolerance;
	o.cone = cone;
	o.impratio = impratio;
}

// ---------------------------------------------------------------------------------------------
// Controller callback (SPEC §5.7)

thread_local MujocoWorldState *g_stepping = nullptr;
thread_local mjData *g_step_data = nullptr; // the data being stepped on this thread

static void control_callback(const mjModel *m, mjData *d) {
	if (g_stepping && g_stepping->m == m && g_step_data == d) {
		MjGuardSuspend suspend; // controllers are user code: a MuJoCo error can't longjmp over them (D78)
		g_stepping->run_controllers();
	}
}

mjData *MujocoWorldState::scratch_data() {
	if (!m) {
		return nullptr;
	}
	mjData *&sd = (g_stepping == this && g_step_data) ? scratch_step : scratch_main;
	if (!sd) {
		sd = mj_makeData(m);
	}
	return sd;
}

mjData *MujocoWorldState::data_for_caller() const {
	return (g_stepping == this && g_step_data) ? g_step_data : d;
}

// ---------------------------------------------------------------------------------------------
// World

const std::vector<int> *InstanceBinding::ids_for(mjtObj p_type) const {
	switch (p_type) {
		case mjOBJ_BODY:
			return &body;
		case mjOBJ_JOINT:
			return &joint;
		case mjOBJ_GEOM:
			return &geom;
		case mjOBJ_SITE:
			return &site;
		case mjOBJ_ACTUATOR:
			return &actuator;
		case mjOBJ_SENSOR:
			return &sensor;
		case mjOBJ_TENDON:
			return &tendon;
		default:
			return nullptr;
	}
}

MujocoWorldState::MujocoWorldState() {
	mj_defaultVFS(&vfs);
	vfs_ready = true;
	mjcb_control = control_callback;
}

MujocoWorldState::~MujocoWorldState() {
	wait_step();
	_wait_compile();
	_free_garbage();
	if (job.m) {
		mj_deleteModel(job.m);
	}
	if (job.root) {
		mj_deleteSpec(job.root);
	}
	for (mjSpec *c : job.child_copies) {
		mj_deleteSpec(c);
	}
	for (InstanceBinding &b : job.bindings) {
		if (b.own_ref) {
			mj_deleteModel(b.own_ref);
		}
	}
	_free_compiled();
	free_server_objects();
	if (vfs_ready) {
		mj_deleteVFS(&vfs);
	}
}

void MujocoWorldState::free_server_objects() {
	wait_step();
	_uncouple_all(); // its collision exceptions name the proxies
	_free_proxies();
	if (PhysicsServer3D *ps = PhysicsServer3D::get_singleton()) {
		for (KeyValue<String, RID> &kv : proxy_shape_cache) {
			ps->free_rid(kv.value);
		}
		if (query_sphere.is_valid()) {
			ps->free_rid(query_sphere);
		}
	}
	proxy_shape_cache.clear();
	query_sphere = RID();
}

void MujocoWorldState::_free_compiled(bool p_defer) {
	wait_step();
	for (mjData **sd : { &scratch_main, &scratch_step }) {
		if (*sd) {
			mj_deleteData(*sd);
			*sd = nullptr;
		}
	}
	write_log.clear();
	state_dirty = false;
	if (d_back) {
		p_defer ? garbage_data.push_back(d_back) : mj_deleteData(d_back);
		d_back = nullptr;
	}
	_free_proxies();
	if (d) {
		p_defer ? garbage_data.push_back(d) : mj_deleteData(d);
		d = nullptr;
	}
	if (m) {
		p_defer ? garbage_models.push_back(m) : mj_deleteModel(m);
		m = nullptr;
	}
	if (root) {
		p_defer ? garbage_specs.push_back(root) : mj_deleteSpec(root);
		root = nullptr;
	}
	for (mjSpec *c : child_copies) {
		p_defer ? garbage_specs.push_back(c) : mj_deleteSpec(c);
	}
	child_copies.clear();
	for (InstanceBinding &b : bindings) {
		if (b.own_ref) {
			p_defer ? garbage_models.push_back(b.own_ref) : mj_deleteModel(b.own_ref);
			b.own_ref = nullptr;
		}
	}
}

void MujocoWorldState::_free_garbage() {
	for (mjData *x : garbage_data) {
		mj_deleteData(x);
	}
	for (mjModel *x : garbage_models) {
		mj_deleteModel(x);
	}
	for (mjSpec *x : garbage_specs) {
		mj_deleteSpec(x);
	}
	garbage_data.clear();
	garbage_models.clear();
	garbage_specs.clear();
}

void MujocoWorldState::add_instance(MujocoModel3D *p_node) {
	if (instances.find(p_node) < 0) {
		instances.push_back(p_node);
	}
	mark_dirty("instance added: " + String(p_node->get_name()));
}

void MujocoWorldState::remove_instance(MujocoModel3D *p_node) {
	instances.erase(p_node);
	for (InstanceBinding &b : bindings) {
		if (b.node == p_node) {
			b.node = nullptr;
		}
	}
	// A background compile in flight mustn't call back into a freed node.
	for (InstanceBinding &b : job.bindings) {
		if (b.node == p_node) {
			b.node = nullptr;
		}
	}
	std::replace(job.order.begin(), job.order.end(), p_node, (MujocoModel3D *)nullptr);
	std::replace(job.failed.begin(), job.failed.end(), p_node, (MujocoModel3D *)nullptr);
	for (std::pair<MujocoModel3D *, String> &pp : job.plan_problems) {
		if (pp.first == p_node) {
			pp.first = nullptr;
		}
	}
	for (int i = monitored.size() - 1; i >= 0; i--) {
		if (monitored[i]->get_instance() == p_node || monitored[i]->get_instance() == nullptr) {
			monitored.remove_at(i);
		}
	}
	mark_dirty("instance removed: " + String(p_node->get_name()));
}

void MujocoWorldState::add_controller(MujocoController *p_controller) {
	if (controllers.find(p_controller) < 0) {
		controllers.push_back(p_controller);
	}
	// Controllers run in tree order (SPEC §5.7).
	std::vector<MujocoController *> v(controllers.ptr(), controllers.ptr() + controllers.size());
	std::sort(v.begin(), v.end(), [](MujocoController *a, MujocoController *b) { return b->is_greater_than(a); });
	controllers.clear();
	for (MujocoController *c : v) {
		controllers.push_back(c);
	}
}

void MujocoWorldState::remove_controller(MujocoController *p_controller) {
	controllers.erase(p_controller);
}

void MujocoWorldState::run_controllers() {
	double dt = m->opt.timestep;
	for (MujocoController *c : controllers) {
		c->_run_substep(dt);
	}
}

void MujocoWorldState::mark_dirty(const String &p_reason) {
	if (!dirty) {
		dirty_reason = p_reason;
	}
	dirty = true;
	dirty_since_usec = Time::get_singleton()->get_ticks_usec();
}

void MujocoWorldState::instance_moved(MujocoModel3D *p_node) {
	InstanceBinding *b = binding_for(p_node);
	if (b) {
		b->pending_move = true;
	}
}

void MujocoWorldState::override_changed(MujocoModel3D *p_node, const String &p_key) {
	if (Engine::get_singleton()->is_editor_hint() || dirty || !m) {
		mark_dirty("override " + p_key);
		return;
	}
	InstanceBinding *b = binding_for(p_node);
	OverrideKey k;
	const RuntimeAttr *a = parse_override_key(p_key, k) ? find_runtime_attr(k.type, k.attr) : nullptr;
	if (!b || !a || !b->ids_for(k.type)) {
		mark_dirty("override " + p_key); // structural: recompile (SPEC §6.5)
		return;
	}
	int rid = mj_name2id(b->ref, k.type, k.name.utf8().get_data());
	const std::vector<int> &ids = *b->ids_for(k.type);
	if (rid < 0 || rid >= (int)ids.size() || ids[rid] < 0) {
		UtilityFunctions::push_warning(vformat("MuJoCo: override '%s' of '%s': no such element.", p_key, p_node->get_name()));
		return;
	}
	Variant value = p_node->get_overrides().get(p_key, Variant());
	wait_for_model_write();
	String err = a->set(m, ids[rid], value);
	if (!err.is_empty()) {
		UtilityFunctions::push_warning(vformat("MuJoCo: override '%s' of '%s': %s.", p_key, p_node->get_name(), err));
		return;
	}
	if (a->needs_set_const) {
		if (in_step) {
			constants_pending = true;
		} else {
			refresh_model_constants(m, d);
		}
	}
}

void MujocoWorldState::initial_state_changed(MujocoModel3D *p_node) {
	if (!Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	InstanceBinding *b = binding_for(p_node);
	if (!b || dirty || !m) {
		mark_dirty("initial state of " + String(p_node->get_name()));
		return;
	}
	apply_initial_state(*b, p_node->get_keyframe(), true);
	_forward_main();
	write_back();
}

void MujocoWorldState::settings_changed(bool p_needs_recompile) {
	if (p_needs_recompile || !m || !isolated.is_empty()) { // isolated instances may compile with new options
		mark_dirty("world settings");
		return;
	}
	_resolve_settings();
	settings.write_options(m->opt);
	_update_gravity();
}

String MujocoWorldState::_options_key() const {
	return vformat("%d/%d/%d/%d/%f/%f/%f", settings.integrator, settings.solver, settings.cone, settings.iterations, settings.timestep, settings.impratio, settings.tolerance);
}

// Runs on the compile worker after the combined compile failed: compiles each instance's spec on
// its own with the world's options, to find the ones that fail by themselves.
void MujocoWorldState::_find_culprits(CompileJob &p_job) {
	if (p_job.bindings.size() < 2 || !p_job.root) {
		return;
	}
	for (InstanceBinding &b : p_job.bindings) {
		if (b.plan_failed || !b.plan_copy) {
			continue;
		}
		mjSpec *t = mj_copySpec(b.plan_copy);
		if (!t) {
			continue;
		}
		t->option = p_job.root->option;
		mjModel *tm = mj_compile(t, &vfs);
		if (tm) {
			mj_deleteModel(tm);
		} else {
			p_job.culprits.push_back({ b.node, String::utf8(mjs_getError(t)) });
		}
		mj_deleteSpec(t);
	}
}

void MujocoWorldState::_resolve_settings() {
	settings = WorldSettings::from_project_settings();
	if (!world_node) {
		return;
	}
	const WorldSettings project = settings;
	const WorldSettings builtin;
	settings = world_node->get_values();
	// options_source: the model's <option> seeds every setting not changed on the node or in
	// Project Settings (SPEC §5.5).
	MujocoModel3D *src = world_node->get_options_source_instance();
	const mjModel *ref = (src && src->get_model().is_valid()) ? src->get_model()->get_reference_model() : nullptr;
	if (ref) {
		const mjOption &o = ref->opt;
		auto seed = [](auto &field, auto project_v, auto builtin_v, auto model_v) {
			if (field == project_v && project_v == builtin_v) {
				field = model_v;
			}
		};
		seed(settings.timestep, project.timestep, builtin.timestep, (double)o.timestep);
		seed(settings.integrator, project.integrator, builtin.integrator, (int)o.integrator);
		seed(settings.solver, project.solver, builtin.solver, (int)o.solver);
		seed(settings.iterations, project.iterations, builtin.iterations, (int)o.iterations);
		seed(settings.tolerance, project.tolerance, builtin.tolerance, (double)o.tolerance);
		seed(settings.cone, project.cone, builtin.cone, (int)o.cone);
		seed(settings.impratio, project.impratio, builtin.impratio, (double)o.impratio);
	}
}

// Gravity follows the World3D's physics space (SPEC §5.5), so runtime changes made through
// PhysicsServer3D reach MuJoCo, unless the MujocoWorld sets a custom gravity.
void MujocoWorldState::_update_gravity() {
	if (!m) {
		return;
	}
	Vector3 g = settings.gravity;
	if (!settings.custom_gravity) {
		World3D *w = Object::cast_to<World3D>(ObjectDB::get_instance(ObjectID(world_id)));
		PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
		if (w && ps) {
			RID space = w->get_space();
			double mag = ps->area_get_param(space, PhysicsServer3D::AREA_PARAM_GRAVITY);
			Vector3 dir = ps->area_get_param(space, PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR);
			g = dir * mag;
		}
	}
	vec_to_mj(g, m->opt.gravity);
}

bool MujocoWorldState::_should_step() const {
	if (settings.paused || halted) {
		return false;
	}
	SceneTree *tree = MujocoServer::get_singleton()->get_tree();
	if (tree && tree->is_paused()) {
		// Like Godot's physics server, MuJoCo stops while the tree is paused, unless the
		// MujocoWorld node keeps processing (process_mode ALWAYS).
		return world_node && world_node->can_process();
	}
	return true;
}

int MujocoWorldState::binding_index_for(const MujocoModel3D *p_node) const {
	for (size_t i = 0; i < bindings.size(); i++) {
		if (bindings[i].node == p_node) {
			return (int)i;
		}
	}
	return -1;
}

InstanceBinding *MujocoWorldState::binding_for(const MujocoModel3D *p_node) {
	int i = binding_index_for(p_node);
	return i >= 0 ? &bindings[i] : nullptr;
}

bool MujocoWorldState::ensure_compiled(bool p_force_sync) {
	if (in_step) {
		return m != nullptr;
	}
	if (job.active && (job.done.load() || p_force_sync)) {
		_finish_compile();
	}
	if (dirty && !job.active) {
		if (_use_background() && !p_force_sync) {
			_start_background_compile();
		} else {
			_compile();
		}
	}
	return m != nullptr;
}

bool MujocoWorldState::_add_model_files(const Ref<MujocoModel> &p_model) {
	String prefix = p_model->get_vfs_prefix();
	if (vfs_prefixes.has(prefix)) {
		return true;
	}
	Dictionary files = p_model->get_files();
	Array keys = files.keys();
	for (int i = 0; i < keys.size(); i++) {
		String key = keys[i];
		PackedByteArray data = files[key];
		String full = prefix + key;
		int r = mj_addBufferVFS(&vfs, full.utf8().get_data(), data.ptr(), (int)data.size());
		if (r != 0 && r != 2) {
			UtilityFunctions::push_error("MuJoCo world: could not add '", full, "' to the file set.");
			return false;
		}
	}
	vfs_prefixes[prefix] = true;
	return true;
}

static void prefix_string(mjString *s, const std::string &prefix) {
	const char *v = mjs_getString(s);
	if (v && v[0]) {
		mjs_setString(s, (prefix + v).c_str());
	}
}

// Points every file reference of a spec copy at the model's files in the world VFS.
static void prefix_asset_files(mjSpec *s, const std::string &prefix) {
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_MESH); e; e = mjs_nextElement(s, e)) {
		prefix_string(mjs_asMesh(e)->file, prefix);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_HFIELD); e; e = mjs_nextElement(s, e)) {
		prefix_string(mjs_asHField(e)->file, prefix);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_SKIN); e; e = mjs_nextElement(s, e)) {
		prefix_string(mjs_asSkin(e)->file, prefix);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_TEXTURE); e; e = mjs_nextElement(s, e)) {
		mjsTexture *t = mjs_asTexture(e);
		prefix_string(t->file, prefix);
		// mjStringVec is only touched through MuJoCo's C accessors (DECISIONS.md D14).
		for (int i = 0; const char *cf = mjs_getInStringVec(t->cubefiles, i); i++) {
			if (cf[0]) {
				mjs_setInStringVec(t->cubefiles, i, (prefix + cf).c_str());
			}
		}
	}
}

static int joint_qpos_size(int type) {
	switch (type) {
		case mjJNT_FREE:
			return 7;
		case mjJNT_BALL:
			return 4;
		default:
			return 1;
	}
}

static int joint_dof_size(int type) {
	switch (type) {
		case mjJNT_FREE:
			return 6;
		case mjJNT_BALL:
			return 3;
		default:
			return 1;
	}
}

static String instance_path(MujocoModel3D *p_node) {
	SceneTree *tree = p_node->get_tree();
	Node *scene_root = nullptr;
	if (tree) {
		scene_root = Engine::get_singleton()->is_editor_hint() ? tree->get_edited_scene_root() : tree->get_current_scene();
	}
	if (scene_root == p_node) {
		return p_node->get_name();
	}
	if (scene_root && scene_root->is_ancestor_of(p_node)) {
		return String(scene_root->get_path_to(p_node));
	}
	String p = String(p_node->get_path());
	if (p.begins_with("/root/")) {
		p = p.substr(6);
	}
	return p;
}

// Attachment frame of a nested instance, relative to the parent body (SPEC §6.2): site pose,
// times offset_transform, times the instance's transform relative to the attachment, times the
// up-axis difference.
bool MujocoWorldState::_nested_frame(const InstanceBinding &b, Frame &r_frame) const {
	if (b.parent < 0 || !b.attachment || !b.node) {
		return false;
	}
	const InstanceBinding &p = bindings[b.parent];
	if (!p.node) {
		return false;
	}
	Transform3D t;
	for (Node *n = b.node; n && n != b.attachment; n = n->get_parent()) {
		if (Node3D *n3 = Object::cast_to<Node3D>(n)) {
			t = n3->get_transform() * t;
		}
	}
	Frame f;
	if (!b.attachment->get_site().is_empty()) {
		int s = mj_name2id(p.ref, mjOBJ_SITE, b.attachment->get_site().utf8().get_data());
		if (s < 0) {
			return false;
		}
		f = Frame::from_pos_quat(p.ref->site_pos + 3 * s, p.ref->site_quat + 4 * s);
	}
	if (b.attachment->get_offset()) {
		f = f.mul(Frame::from_transform(b.attachment->get_offset_transform()));
	}
	f = f.mul(Frame::from_transform(t));
	f = f.mul(up_axis_frame(p.node->get_up_axis()).inverse().mul(up_axis_frame(b.node->get_up_axis())));
	r_frame = f;
	return true;
}

bool MujocoWorldState::_use_background() const {
	return settings.background_recompile && m != nullptr && settings.step_mode == 0 && !Engine::get_singleton()->is_editor_hint();
}

void MujocoWorldState::_compile() {
	if (job.active) {
		_wait_compile();
		_finish_compile();
		if (!dirty) {
			return;
		}
	}
	_prepare_compile();
	_free_garbage();
	_build_instances(job);
	job.m = job.bindings.empty() ? nullptr : mj_compile(job.root, &vfs);
	if (!job.m) {
		_find_culprits(job);
	}
	job.done = true;
	_finish_compile();
}

void MujocoWorldState::_start_background_compile() {
	_prepare_compile();
	background_compiles++;
	if (job.bindings.empty()) {
		job.done = true;
		return;
	}
	// Only the spec and the world's file set are touched on the worker; nothing of Godot.
	job.thread = std::thread([this]() {
		_free_garbage(); // the previous swap's model, off the main thread
		_build_instances(job);
		job.m = mj_compile(job.root, &vfs);
		if (!job.m) {
			_find_culprits(job);
		}
		job.done = true;
	});
}

void MujocoWorldState::_wait_compile() {
	if (job.thread.joinable()) {
		job.thread.join();
	}
}

// Builds the new world spec (main thread: it reads the scene). The new build's containers are
// swapped into the members for the duration, so the compile code below works on them, then
// swapped back: the current model, bindings and settings stay intact and keep simulating.
void MujocoWorldState::_prepare_compile() {
	job.active = true;
	job.done = false;
	job.m = nullptr;
	job.root = nullptr;
	job.child_copies.clear();
	job.bindings.clear();
	job.static_watched.clear();
	job.slots.clear();
	job.static_geoms.clear();
	job.mirror_records.clear();
	job.order.clear();
	job.failed.clear();
	job.culprits.clear();
	job.plan_problems.clear();
	job.equalities.clear();
	for (const WorldEquality &we : world_equalities) {
		job.equalities.push_back({ we.name, we.type, Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(we.inst_a)),
				Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(we.inst_b)), we.body_a, we.body_b });
	}
	job.errors = String();
	job.t0 = Time::get_singleton()->get_ticks_usec();
	job.editor = Engine::get_singleton()->is_editor_hint();
	job.reason = dirty_reason;
	job.settings = settings;
	dirty = false;
	dirty_reason = String();
	bool editor = job.editor;

	std::swap(bindings, job.bindings);
	std::swap(child_copies, job.child_copies);
	std::swap(root, job.root);
	std::swap(settings, job.settings);
	std::swap(static_watched, job.static_watched);
	std::swap(mirror_slots, job.slots);
	std::swap(adopt_slots, job.adopt_slots);
	std::swap(couple_slots, job.couple_slots);

	bindings.clear();
	_resolve_settings();

	std::vector<MujocoModel3D *> order(instances.ptr(), instances.ptr() + instances.size());
	std::sort(order.begin(), order.end(), [](MujocoModel3D *a, MujocoModel3D *b) { return b->is_greater_than(a); });

	root = mj_makeSpec();
	mjs_setString(root->modelname, "godot_mujoco_world");
	settings.write_options(root->option);
	vec_to_mj(settings.gravity, root->option.gravity);
	root->strippath = 0;

	String errors;
	HashMap<String, bool> used_prefixes;
	std::vector<MujocoModel3D *> failed;
	auto fail = [&](MujocoModel3D *node, const String &msg) {
		errors += vformat("Instance '%s': %s\n", node->get_name(), msg);
		failed.push_back(node);
		job.plan_problems.push_back({ node, msg });
	};

	String options_key = _options_key();
	for (MujocoModel3D *node : order) {
		Ref<MujocoModel> model = node->get_model();
		if (Isolation *iso = isolated.getptr(ObjectID(node->get_instance_id()))) {
			bool same = model.is_valid() && iso->revision == model->get_revision() && iso->overrides == String(Variant(node->get_overrides())) && iso->options == options_key;
			if (same) {
				fail(node, iso->error + " (left out of the world until its model, overrides or the world's options change)");
				continue;
			}
			isolated.erase(ObjectID(node->get_instance_id()));
		}
		if (model.is_null()) {
			continue;
		}
		// Composition (SPEC §6.2): a nested instance needs an attachment and a compiled parent.
		MujocoModel3D *parent_node = node->find_parent_instance();
		MujocoAttachment3D *attachment = nullptr;
		int parent_index = -1;
		if (parent_node) {
			attachment = node->find_attachment_to(parent_node);
			if (!attachment) {
				fail(node, vformat("it's under MujocoModel3D '%s' without a MujocoAttachment3D in between (SPEC section 6.2).", parent_node->get_name()));
				continue;
			}
			parent_index = binding_index_for(parent_node);
			if (parent_index < 0) {
				fail(node, vformat("its parent instance '%s' isn't compiled.", parent_node->get_name()));
				continue;
			}
		}
		const mjModel *ref = model->get_reference_model();
		if (!ref) {
			fail(node, model->get_reference_error());
			continue;
		}
		// The spec work (copy, overrides, attach) runs with the compile, off the main thread
		// (SPEC §6.5); here the scene is read and the plan recorded in the binding.
		model->get_attach_spec(); // build the model's cached specs on the main thread
		if (!_add_model_files(model)) {
			fail(node, "could not load the model's files.");
			continue;
		}

		String prefix = instance_path(node) + "/";
		if (used_prefixes.has(prefix)) {
			int k = 2;
			while (used_prefixes.has(vformat("%s#%d/", prefix.trim_suffix("/"), k))) {
				k++;
			}
			prefix = vformat("%s#%d/", prefix.trim_suffix("/"), k);
		}
		used_prefixes[prefix] = true;

		InstanceBinding b;
		b.node = node;
		b.model = model;
		b.ref = ref;
		b.ref_hold = model->get_reference_model_shared();
		b.prefix = prefix;
		b.parent = parent_index;
		b.attachment = attachment;
		b.plan_overrides = node->get_overrides().duplicate(true);
		b.plan_vfs_prefix = std::string(model->get_vfs_prefix().utf8().get_data());
		b.plan_name = String(node->get_name());

		if (parent_index < 0) {
			b.frame = Frame::from_transform(node->get_global_transform()).mul(up_axis_frame(node->get_up_axis()));
		} else {
			const InstanceBinding &p = bindings[parent_index];
			String site = attachment->get_site();
			String body = attachment->get_body();
			int rb = -1;
			if (!site.is_empty()) {
				int rs = mj_name2id(p.ref, mjOBJ_SITE, site.utf8().get_data());
				rb = rs >= 0 ? p.ref->site_bodyid[rs] : -1;
				if (rs < 0) {
					fail(node, vformat("attachment '%s' names site '%s', which '%s' doesn't have.", attachment->get_name(), site, parent_node->get_name()));
				}
			} else if (!body.is_empty()) {
				rb = body == "world" ? 0 : mj_name2id(p.ref, mjOBJ_BODY, body.utf8().get_data());
				if (rb < 0) {
					fail(node, vformat("attachment '%s' names body '%s', which '%s' doesn't have.", attachment->get_name(), body, parent_node->get_name()));
				}
			} else {
				fail(node, vformat("attachment '%s' names no body or site.", attachment->get_name()));
			}
			if (rb < 0) {
				continue;
			}
			Frame local;
			_nested_frame(b, local);
			if (rb == 0) {
				if (p.parent >= 0) {
					fail(node, "attaching to the world body of a nested instance isn't supported.");
					continue;
				}
				b.attached_to_world_body = true;
				b.frame = p.frame.mul(local);
			} else {
				b.plan_target = std::string(p.prefix.utf8().get_data()) + mj_id2name(p.ref, mjOBJ_BODY, rb);
				b.frame = local;
			}
		}
		bindings.push_back(b);

		// A model <option> that differs from the world settings is ignored (SPEC §5.5).
		String warn_key = vformat("%d:%d", (int64_t)model->get_instance_id(), (int64_t)model->get_revision());
		MujocoModel3D *src = world_node ? world_node->get_options_source_instance() : nullptr;
		if (!warned_options.has(warn_key) && src != node) {
			warned_options[warn_key] = true;
			mjOption def;
			mj_defaultOption(&def);
			const mjOption &o = ref->opt;
			PackedStringArray diffs;
			auto check = [&](const char *name, double model_v, double default_v, double world_v) {
				if (model_v != default_v && model_v != world_v) {
					diffs.push_back(vformat("%s=%s (world uses %s)", name, model_v, world_v));
				}
			};
			check("timestep", o.timestep, def.timestep, settings.timestep);
			check("integrator", o.integrator, def.integrator, settings.integrator);
			check("solver", o.solver, def.solver, settings.solver);
			check("iterations", o.iterations, def.iterations, settings.iterations);
			check("tolerance", o.tolerance, def.tolerance, settings.tolerance);
			check("cone", o.cone, def.cone, settings.cone);
			check("impratio", o.impratio, def.impratio, settings.impratio);
			if (!diffs.is_empty()) {
				UtilityFunctions::push_warning(vformat("MuJoCo: model of '%s' sets <option> values that the world settings replace: %s.",
						node->get_name(), String(", ").join(diffs)));
			}
		}
	}

	// Shared static geometry (SPEC §6.4) as fixed geoms on the world body, and mirrors (SPEC §7.3)
	// as mocap bodies.
	static_watched.clear();
	std::vector<std::pair<String, ObjectID>> static_geoms;
	std::vector<MirrorRecord> mirror_records;
	if ((settings.share_static_geometry || settings.mirror_layers != 0) && !bindings.empty()) {
		SceneTree *tree = MujocoServer::get_singleton()->get_tree();
		Node *scan = nullptr;
		if (tree) {
			scan = editor ? tree->get_edited_scene_root() : (Node *)tree->get_root();
		}
		GodotShareSettings ss;
		ss.share_static = settings.share_static_geometry;
		ss.share_layers = (uint32_t)settings.share_layers;
		ss.share_radius = settings.share_radius;
		ss.mirror_layers = (uint32_t)settings.mirror_layers;
		for (const Adopted &a : adopted) {
			ss.skip.push_back(a.node); // simulated by MuJoCo, not mirrored (SPEC §7.5)
		}
		for (const InstanceBinding &b : bindings) {
			if (b.parent < 0) {
				ss.centers.push_back(Vector3(b.frame.pos[0], b.frame.pos[1], b.frame.pos[2]));
			}
		}
		if (ss.share_radius > 0) {
			// share_radius is measured from instance origins, grown by each model's extent.
			double extent = 0;
			for (const InstanceBinding &b : bindings) {
				extent = MAX(extent, (double)b.ref->stat.extent);
			}
			ss.share_radius += extent;
		}
		GodotShareResult res;
		share_godot_bodies(root, scan, world_id, ss, res);
		for (const StaticWatch &sw : res.watched) {
			if (sw.check_transform) {
				static_watched.push_back(sw); // mirrors are tracked by the mirror code
			}
		}
		static_geoms = res.geoms;
		mirror_records = res.mirrors;
		for (const String &w : res.warnings) {
			if (!warned_options.has("static:" + w)) { // once per message, not on every recompile
				warned_options["static:" + w] = true;
				UtilityFunctions::push_warning("MuJoCo shared Godot bodies: " + w);
			}
		}
		for (ObjectID id : res.shapes) {
			MujocoServer::get_singleton()->watch_shape(Object::cast_to<Resource>(ObjectDB::get_instance(id)));
		}
	}

	// Spare mocap bodies for mirrors that appear after compiling (SPEC §7.3).
	mirror_slots.clear();
	if (!editor && settings.mirror_layers != 0 && !bindings.empty()) {
		_add_pool_spares(root);
	}
	// Spare free bodies for adoption (SPEC §7.5), and exact slots.
	// Only worlds that can adopt pay for the spares (each is a free body, 6 dofs).
	adopt_slots.clear();
	bool can_adopt = !exact_registry.is_empty();
	for (const InstanceBinding &b : bindings) {
		can_adopt = can_adopt || (b.node && b.node->get_interaction_radius() > 0);
	}
	if (!editor && can_adopt) {
		_add_adoption_slots(root);
	}
	// Free spares for reaction coupling (DECISIONS.md D53), after every body they must not touch.
	couple_slots.clear();
	if (!editor && settings.coupling == 1 && settings.mirror_layers != 0 && !bindings.empty()) {
		std::vector<String> mirror_bodies;
		for (const MirrorRecord &mr : mirror_records) {
			mirror_bodies.push_back(mr.body_name);
		}
		_add_coupling_slots(root, mirror_bodies);
	}


	job.static_geoms = static_geoms;
	job.mirror_records = mirror_records;
	job.order = order;
	job.failed = failed;
	job.errors = errors;
	std::swap(bindings, job.bindings);
	std::swap(child_copies, job.child_copies);
	std::swap(root, job.root);
	std::swap(settings, job.settings);
	std::swap(static_watched, job.static_watched);
	std::swap(mirror_slots, job.slots);
	std::swap(adopt_slots, job.adopt_slots);
	std::swap(couple_slots, job.couple_slots);
}

// Transforms the world-referenced points of a flex position vector (x y z per entry) by a pose.
static int transform_world_points(mjDoubleVec *p_points, const mjStringVec *p_bodies, const double p_pos[3], const double p_quat[4]) {
	int n = 0;
	const double *src = mjs_getDouble(p_points, &n);
	if (!src || n < 3) {
		return 0;
	}
	std::vector<double> out(src, src + n);
	int moved = 0;
	for (int i = 0; 3 * i + 2 < n; i++) {
		const char *body = mjs_getInStringVec(p_bodies, i);
		if (!body || strcmp(body, "world") != 0) {
			continue;
		}
		double r[3];
		mju_rotVecQuat(r, out.data() + 3 * i, p_quat);
		for (int k = 0; k < 3; k++) {
			out[3 * i + k] = r[k] + p_pos[k];
		}
		moved++;
	}
	if (moved) {
		mjs_setDouble(p_points, out.data(), n);
	}
	return moved;
}

void MujocoWorldState::_place_world_flex_points(mjSpec *p_spec, const Frame &p_frame, bool p_nested, const String &p_name, String &r_errors) {
	for (mjsElement *e = mjs_firstElement(p_spec, mjOBJ_FLEX); e; e = mjs_nextElement(p_spec, e)) {
		mjsFlex *f = mjs_asFlex(e);
		int moved = transform_world_points(f->vert, f->vertbody, p_frame.pos, p_frame.quat) + transform_world_points(f->node, f->nodebody, p_frame.pos, p_frame.quat);
		if (moved && p_nested) {
			UtilityFunctions::push_warning(vformat("MuJoCo: instance '%s': flex '%s' has points fixed to the world; a nested instance places them relative to the world, not its parent body.",
					p_name, String::utf8(mjs_getString(mjs_getName(e)))));
		}
	}
}

// Copies each instance's model spec, applies its overrides and attaches it to the new root spec.
// Runs on the compile worker: it touches only MuJoCo specs and the plan recorded on the main
// thread (model specs are read under the model's lock, in case a model is edited meanwhile).
void MujocoWorldState::_build_instances(CompileJob &p_job) {
	mjsBody *root_world = mjs_findBody(p_job.root, "world");
	mjtSize memory = 0;
	bool memory_set = false;
	auto instance_error = [&p_job](InstanceBinding &b, const String &p_msg) {
		p_job.errors += vformat("Instance '%s': %s\n", b.plan_name, p_msg);
		b.plan_messages.push_back(p_msg);
	};
	for (InstanceBinding &b : p_job.bindings) {
		if (b.parent >= 0 && p_job.bindings[b.parent].plan_failed) {
			b.plan_failed = true;
			instance_error(b, "its parent instance failed.");
			continue;
		}
		mjSpec *copy = b.model->copy_attach_spec();
		b.plan_copy = copy;
		if (!copy) {
			b.plan_failed = true;
			instance_error(b, "could not copy the model spec.");
			continue;
		}
		p_job.child_copies.push_back(copy);
		if (copy->memory > 0) {
			memory += copy->memory;
			memory_set = true;
		}
		// Overrides (SPEC §5.2). Structural ones change the element layout, so the instance gets
		// its own reference model, compiled from the model's keyed spec with the same overrides.
		PackedStringArray warnings;
		bool structural = apply_overrides_to_spec(copy, b.plan_overrides, warnings);
		for (const String &w : warnings) {
			UtilityFunctions::push_warning(vformat("MuJoCo: instance '%s': %s", b.plan_name, w));
			b.plan_messages.push_back(w);
		}
		if (structural) {
			mjSpec *tmp = b.model->copy_named_spec();
			if (!tmp) {
				b.plan_failed = true;
				instance_error(b, "could not copy the model spec.");
				continue;
			}
			PackedStringArray ignored;
			apply_overrides_to_spec(tmp, b.plan_overrides, ignored);
			// Against the world's file set (built before the job, unchanged during it), not the
			// model's: a reimport on the main thread may free the model's meanwhile.
			prefix_asset_files(tmp, b.plan_vfs_prefix);
			mjs_setString(tmp->compiler.meshdir, "");
			mjs_setString(tmp->compiler.texturedir, "");
			tmp->strippath = 0;
			b.own_ref = mj_compile(tmp, &vfs);
			String err = b.own_ref ? String() : String::utf8(mjs_getError(tmp));
			mj_deleteSpec(tmp);
			if (!b.own_ref) {
				b.plan_failed = true;
				instance_error(b, "with its overrides: " + err);
				continue;
			}
			b.ref = b.own_ref;
		}
		prefix_asset_files(copy, b.plan_vfs_prefix);
		mjs_setString(copy->compiler.meshdir, "");
		mjs_setString(copy->compiler.texturedir, "");
		copy->strippath = 0;

		// The world body's contents go into one frame, which is attached (SPEC §6.1).
		mjsBody *cwb = mjs_findBody(copy, "world");
		std::vector<mjsElement *> top;
		for (mjtObj type : { mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_FRAME }) {
			for (mjsElement *e = mjs_firstChild(cwb, type, 0); e; e = mjs_nextChild(cwb, e, 0)) {
				if (!mjs_getFrame(e)) {
					top.push_back(e);
				}
			}
		}
		mjsFrame *wrap = mjs_addFrame(cwb, nullptr);
		for (mjsElement *e : top) {
			mjs_setFrame(e, wrap);
		}
		// Flex vertices and nodes attached to the world body (pinned vertices, trilinear/quadratic
		// rest shapes) aren't children of the frame: give them the instance pose explicitly.
		_place_world_flex_points(copy, b.frame, !b.plan_target.empty(), b.plan_name, p_job.errors);
		mjsElement *target = root_world->element;
		if (!b.plan_target.empty()) {
			mjsBody *pb = mjs_findBody(p_job.root, b.plan_target.c_str());
			if (!pb) {
				b.plan_failed = true;
				instance_error(b, "the parent body isn't in the world: " + String::utf8(b.plan_target.c_str()));
				continue;
			}
			target = pb->element;
		}
		mjsElement *att = mjs_attach(target, wrap->element, b.prefix.utf8().get_data(), "");
		if (!att) {
			b.plan_failed = true;
			instance_error(b, "attach failed: " + String::utf8(mjs_getError(p_job.root)));
			continue;
		}
		mjsFrame *af = mjs_asFrame(att);
		mju_copy3(af->pos, b.frame.pos);
		mju_copy4(af->quat, b.frame.quat);
	}
	// World equalities, between bodies of the attached instances (inactive until activated).
	for (const CompileJob::Equality &e : p_job.equalities) {
		auto full_name = [&](MujocoModel3D *p_inst, const String &p_body, String &r_name) -> bool {
			if (!p_inst) {
				r_name = "world";
				return true;
			}
			for (const InstanceBinding &b : p_job.bindings) {
				if (b.node == p_inst && !b.plan_failed) {
					r_name = b.prefix + p_body;
					return true;
				}
			}
			return false;
		};
		String n1, n2;
		if (!full_name(e.inst_a, e.body_a, n1) || !full_name(e.inst_b, e.body_b, n2)) {
			continue; // an instance isn't in this world (yet): the equality waits for it
		}
		mjsEquality *eq = mjs_addEquality(p_job.root, nullptr);
		mjs_setName(eq->element, e.name.utf8().get_data());
		eq->type = (mjtEq)e.type;
		eq->objtype = mjOBJ_BODY;
		mjs_setString(eq->name1, n1.utf8().get_data());
		mjs_setString(eq->name2, n2.utf8().get_data());
		eq->active = 0;
	}
	if (p_job.settings.arena_size > 0) {
		p_job.root->memory = p_job.settings.arena_size;
	} else if (memory_set) {
		p_job.root->memory = memory;
	}
}

// Swaps in the compiled build (main thread, at the start of a tick), carrying the state over.
void MujocoWorldState::_finish_compile() {
	_wait_compile();
	sync_threaded(); // the old model's latest state is carried over
	job.active = false;
	bool editor = job.editor;
	String reason = job.reason;
	uint64_t t0 = job.t0;

	// Keep the state of instances that survive the recompile (SPEC §6.5).
	struct Saved {
		MujocoModel3D *node;
		uint64_t revision;
		int64_t nq, nv;
		std::vector<mjtNum> qpos, qvel, ctrl;
		std::vector<mjtNum> mocap; // 7 per body of the reference model (pos, quat); NaN: not mocap
	};
	std::vector<Saved> saved;
	double old_time = d ? d->time : 0.0;
	if (m && d && !editor) {
		for (InstanceBinding &b : bindings) {
			if (!b.node || !b.model.is_valid()) {
				continue;
			}
			Saved s{ b.node, b.model->get_revision(), b.ref->nq, b.ref->nv, {}, {}, {}, {} };
			// Mocap bodies driven from scripts keep their pose (D68).
			for (int wb : b.body) {
				int mc = wb > 0 ? m->body_mocapid[wb] : -1;
				for (int k = 0; k < 7; k++) {
					s.mocap.push_back(mc < 0 ? NAN : (k < 3 ? d->mocap_pos[3 * mc + k] : d->mocap_quat[4 * mc + k - 3]));
				}
			}
			for (int w : b.qpos) {
				s.qpos.push_back(d->qpos[w]);
			}
			for (int w : b.dof) {
				s.qvel.push_back(d->qvel[w]);
			}
			for (int w : b.actuator) {
				s.ctrl.push_back(d->ctrl[w]);
			}
			saved.push_back(std::move(s));
		}
	}
	// Equality constraints keep their on/off state and their data (MujocoEquality.activate() rewrites
	// the anchor), matched by world name; otherwise a recompile would drop a held object.
	struct SavedEquality {
		String name;
		mjtByte active;
		mjtNum data[mjNEQDATA];
	};
	std::vector<SavedEquality> saved_eq;
	if (m && d && !editor) {
		for (int e = 0; e < m->neq; e++) {
			const char *nm = mj_id2name(m, mjOBJ_EQUALITY, e);
			if (!nm || !nm[0]) {
				continue;
			}
			SavedEquality se;
			se.name = String::utf8(nm);
			se.active = d->eq_active[e];
			mju_copy(se.data, m->eq_data + mjNEQDATA * e, mjNEQDATA);
			saved_eq.push_back(se);
		}
	}

	std::vector<ObjectID> old_mirror_nodes;
	for (const Mirror &mi : mirrors) {
		old_mirror_nodes.push_back(mi.node);
	}
	std::vector<AdoptCarry> adopt_carry;
	if (d_back && !coupled.empty()) {
		// Threaded: the finished step's coupling impulses are applied one tick late, at the next tick.
		// That tick runs on the new model, after uncoupling: apply them now or they're lost (D72).
		_couple_end(d, last_substeps);
	}
	_uncouple_all(); // coupled again by the next tick, in the new model
	_capture_adopted(adopt_carry);

	_free_compiled(_use_background()); // freeing a robot's model takes milliseconds: deferred
	bindings = std::move(job.bindings);
	child_copies = std::move(job.child_copies);
	root = job.root;
	job.root = nullptr;
	settings = job.settings;
	static_watched = std::move(job.static_watched);
	mirror_slots = std::move(job.slots);
	adopt_slots = std::move(job.adopt_slots);
	couple_slots = std::move(job.couple_slots);
	m = job.m;
	job.m = nullptr;
	std::vector<std::pair<String, ObjectID>> static_geoms = std::move(job.static_geoms);
	std::vector<MirrorRecord> mirror_records = std::move(job.mirror_records);
	std::vector<MujocoModel3D *> order = std::move(job.order);
	std::vector<MujocoModel3D *> failed = std::move(job.failed);
	String errors = job.errors;
	body_owner.clear();
	geom_owner.clear();
	// Each instance's problems in this compile, shown as its node's configuration warnings.
	std::unordered_map<MujocoModel3D *, PackedStringArray> problems;
	for (const std::pair<MujocoModel3D *, String> &pp : job.plan_problems) {
		if (pp.first) {
			problems[pp.first].push_back(pp.second);
		}
	}
	job.plan_problems.clear();
	{
		std::vector<int> remap(bindings.size(), -1);
		std::vector<InstanceBinding> kept;
		for (size_t i = 0; i < bindings.size(); i++) {
			InstanceBinding &b = bindings[i];
			if (b.node) {
				problems[b.node].append_array(b.plan_messages);
			}
			if (b.plan_failed) {
				failed.push_back(b.node);
				if (b.own_ref) {
					mj_deleteModel(b.own_ref);
				}
				continue;
			}
			remap[i] = (int)kept.size();
			kept.push_back(b);
		}
		for (InstanceBinding &b : kept) {
			b.parent = b.parent >= 0 ? remap[b.parent] : -1;
		}
		bindings = std::move(kept);
	}
	if (!bindings.empty() && !m) {
		String err = String::utf8(mjs_getError(root));
		errors += String("MuJoCo compile error: ") + err + "\n";
		if (err.contains("flex elasticity") && err.contains("integrator")) {
			// The integrator is a world setting (SPEC §5.5): one soft body decides it for every instance.
			errors += "Hint: set MujocoWorld.integrator (or physics/mujoco/integrator) to Euler; the integrator applies to the whole World3D.\n";
		}
	}

	std::vector<std::pair<MujocoModel3D *, String>> culprits = std::move(job.culprits);
	if (!bindings.empty() && !m) {
		String err = String::utf8(mjs_getError(root));
		if (!culprits.empty() && culprits.size() < bindings.size()) {
			for (const std::pair<MujocoModel3D *, String> &c : culprits) {
				problems[c.first].push_back("Left out of the world: it doesn't compile with the world's options: " + c.second);
			}
		} else {
			for (const InstanceBinding &b : bindings) {
				if (b.node) {
					problems[b.node].push_back("The MuJoCo world doesn't compile: " + err);
				}
			}
		}
	}
	_publish_problems(problems);
	if (!m && !culprits.empty() && culprits.size() < bindings.size()) {
		// Only some instances fail on their own: leave them out and compile the rest right away.
		String key = _options_key();
		for (const std::pair<MujocoModel3D *, String> &c : culprits) {
			Isolation iso;
			iso.revision = c.first->get_model().is_valid() ? c.first->get_model()->get_revision() : 0;
			iso.overrides = String(Variant(c.first->get_overrides()));
			iso.options = key;
			iso.error = c.second;
			isolated[ObjectID(c.first->get_instance_id())] = iso;
			errors += vformat("Instance '%s' doesn't compile with the world's options and is left out: %s\n", c.first->get_name(), c.second);
			if (c.second.contains("flex elasticity") && c.second.contains("integrator")) {
				errors += "Hint: set MujocoWorld.integrator (or physics/mujoco/integrator) to Euler; the integrator applies to the whole World3D.\n";
			}
		}
		mark_dirty("instances left out after a failed compile");
	}
	if (!m) {
		for (InstanceBinding &b : bindings) {
			if (b.own_ref) {
				mj_deleteModel(b.own_ref);
				b.own_ref = nullptr;
			}
		}
		bindings.clear();
		for (MujocoModel3D *node : order) {
			if (node) {
				node->_mj_compiled(nullptr);
			}
		}
		last_error = errors.strip_edges();
		last_compile_msec = (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0;
		if (!last_error.is_empty()) {
			UtilityFunctions::push_error("MuJoCo world: ", last_error);
		}
		generation++;
		_emit_compiled(last_error.is_empty(), last_error);
		return;
	}

	d = mj_makeData(m);
	_update_gravity();
	body_owner.assign(m->nbody, -1);
	geom_owner.assign(m->ngeom, -1);
	geom_static.assign(m->ngeom, ObjectID());
	for (const std::pair<String, ObjectID> &sg : static_geoms) {
		int g = mj_name2id(m, mjOBJ_GEOM, sg.first.utf8().get_data());
		if (g >= 0) {
			geom_static[g] = sg.second;
		}
	}
	static_geom_count = 0;
	mirrors.clear();
	pending_mirrors.clear(); // every mirrored body in the tree was compiled in
	warned_pool_empty = false;
	for (const MirrorRecord &mr : mirror_records) {
		int body = mj_name2id(m, mjOBJ_BODY, mr.body_name.utf8().get_data());
		if (body < 0 || m->body_mocapid[body] < 0) {
			continue;
		}
		Mirror mi;
		mi.node = mr.node;
		mi.rid = mr.rid;
		MirrorPart part;
		part.mocap = m->body_mocapid[body];
		mi.parts.push_back(part);
		for (int g = m->body_geomadr[body]; g >= 0 && g < m->body_geomadr[body] + m->body_geomnum[body]; g++) {
			mi.geoms.push_back(g);
		}
		mju_copy3(mi.pos, m->body_pos + 3 * body);
		mju_copy4(mi.quat, m->body_quat + 4 * body);
		if (CollisionObject3D *co = Object::cast_to<CollisionObject3D>(ObjectDB::get_instance(mr.node))) {
			mi.layer = co->get_collision_layer();
			mi.mask = co->get_collision_mask();
			for (int c = 0; c < co->get_child_count(); c++) {
				CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(co->get_child(c));
				mi.shape_count += (cs && !cs->is_disabled() && cs->get_shape().is_valid()) ? 1 : 0;
			}
		}
		mirrors.push_back(mi);
	}
	_bind_pool_spares();
	_bind_adoption_slots();
	_bind_coupling_slots();
	_restore_adopted(adopt_carry); // adopted bodies keep going in the new model
	// Bodies mirrored from the pool while the compile ran: mirror them again in the new model.
	for (ObjectID id : old_mirror_nodes) {
		if (_mirror_index(id) < 0) {
			pending_mirrors.push_back(id);
		}
	}
	for (const std::pair<String, ObjectID> &sg : static_geoms) {
		if (sg.first.begins_with("__static/")) {
			static_geom_count++;
		}
	}

	for (size_t bi = 0; bi < bindings.size(); bi++) {
		InstanceBinding &b = bindings[bi];
		const mjModel *ref = b.ref;
		auto map_ids = [&](mjtObj type, int64_t count, std::vector<int> &out) {
			out.assign(count, -1);
			for (int64_t i = 0; i < count; i++) {
				if (type == mjOBJ_BODY && i == 0) {
					out[i] = 0;
					continue;
				}
				const char *n = mj_id2name(ref, type, (int)i);
				if (!n) {
					continue;
				}
				std::string full = std::string(b.prefix.utf8().get_data()) + n;
				out[i] = mj_name2id(m, type, full.c_str());
			}
		};
		map_ids(mjOBJ_BODY, ref->nbody, b.body);
		map_ids(mjOBJ_JOINT, ref->njnt, b.joint);
		map_ids(mjOBJ_GEOM, ref->ngeom, b.geom);
		map_ids(mjOBJ_SITE, ref->nsite, b.site);
		map_ids(mjOBJ_ACTUATOR, ref->nu, b.actuator);
		map_ids(mjOBJ_SENSOR, ref->nsensor, b.sensor);
		map_ids(mjOBJ_TENDON, ref->ntendon, b.tendon);

		b.qpos.assign(ref->nq, -1);
		b.dof.assign(ref->nv, -1);
		for (int64_t j = 0; j < ref->njnt; j++) {
			int w = b.joint[j];
			ERR_CONTINUE(w < 0);
			int type = ref->jnt_type[j];
			for (int k = 0; k < joint_qpos_size(type); k++) {
				b.qpos[ref->jnt_qposadr[j] + k] = m->jnt_qposadr[w] + k;
			}
			for (int k = 0; k < joint_dof_size(type); k++) {
				b.dof[ref->jnt_dofadr[j] + k] = m->jnt_dofadr[w] + k;
			}
		}
		b.sensordata.assign(ref->nsensordata, -1);
		for (int64_t s = 0; s < ref->nsensor; s++) {
			int w = b.sensor[s];
			ERR_CONTINUE(w < 0);
			for (int k = 0; k < ref->sensor_dim[s]; k++) {
				b.sensordata[ref->sensor_adr[s] + k] = m->sensor_adr[w] + k;
			}
		}
		for (int64_t g = 0; g < ref->ngeom; g++) {
			if (b.geom[g] >= 0) {
				geom_owner[b.geom[g]] = (int)bi;
			}
		}
		for (int64_t i = 1; i < ref->nbody; i++) {
			if (b.body[i] > 0) {
				body_owner[b.body[i]] = (int)bi;
			}
			if (ref->body_parentid[i] != 0 || b.body[i] < 0) {
				continue;
			}
			bool free_root = ref->body_jntnum[i] > 0 && ref->jnt_type[ref->body_jntadr[i]] == mjJNT_FREE;
			if (!free_root) {
				InstanceBinding::Local l;
				l.world_id = b.body[i];
				mju_copy3(l.pos, ref->body_pos + 3 * i);
				mju_copy4(l.quat, ref->body_quat + 4 * i);
				b.welded_roots.push_back(l);
			}
		}
		for (int64_t g = 0; g < ref->ngeom; g++) {
			if (ref->geom_bodyid[g] == 0 && b.geom[g] >= 0) {
				InstanceBinding::Local l;
				l.world_id = b.geom[g];
				mju_copy3(l.pos, ref->geom_pos + 3 * g);
				mju_copy4(l.quat, ref->geom_quat + 4 * g);
				b.world_geoms.push_back(l);
			}
		}
		for (int64_t s = 0; s < ref->nsite; s++) {
			if (ref->site_bodyid[s] == 0 && b.site[s] >= 0) {
				InstanceBinding::Local l;
				l.world_id = b.site[s];
				mju_copy3(l.pos, ref->site_pos + 3 * s);
				mju_copy4(l.quat, ref->site_quat + 4 * s);
				b.world_sites.push_back(l);
			}
		}

		// Initial state: carried over from before the recompile, or from the instance's keyframe.
		bool restored = false;
		for (const Saved &s : saved) {
			if (s.node == b.node && s.revision == b.model->get_revision() && s.nq == ref->nq && s.nv == ref->nv &&
					s.qpos.size() == b.qpos.size() && s.qvel.size() == b.dof.size()) {
				for (size_t k = 0; k < b.qpos.size(); k++) {
					d->qpos[b.qpos[k]] = s.qpos[k];
				}
				for (size_t k = 0; k < b.dof.size(); k++) {
					d->qvel[b.dof[k]] = s.qvel[k];
				}
				for (size_t k = 0; k < b.actuator.size() && k < s.ctrl.size(); k++) {
					d->ctrl[b.actuator[k]] = s.ctrl[k];
				}
				for (size_t rb = 0; rb < b.body.size() && 7 * rb + 6 < s.mocap.size(); rb++) {
					int mc = b.body[rb] > 0 ? m->body_mocapid[b.body[rb]] : -1;
					if (mc >= 0 && !std::isnan(s.mocap[7 * rb])) {
						mju_copy3(d->mocap_pos + 3 * mc, &s.mocap[7 * rb]);
						mju_copy4(d->mocap_quat + 4 * mc, &s.mocap[7 * rb + 3]);
					}
				}
				restored = true;
				break;
			}
		}
		if (!restored) {
			apply_initial_state(b, b.node->get_keyframe(), true);
		}
	}
	for (const SavedEquality &se : saved_eq) {
		int e = mj_name2id(m, mjOBJ_EQUALITY, se.name.utf8().get_data());
		if (e >= 0) {
			d->eq_active[e] = se.active;
			mju_copy(m->eq_data + mjNEQDATA * e, se.data, mjNEQDATA);
		}
	}
	d->time = old_time;
	halted = false; // a recompile resumes a world a MuJoCo error halted (D78)
	_forward_main();

	generation++;
	recompiles++;
	last_error = errors.strip_edges();
	last_compile_msec = (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0;
	if (!last_error.is_empty()) {
		UtilityFunctions::push_error("MuJoCo world: ", last_error);
	}
	UtilityFunctions::print_verbose(vformat("MuJoCo world compiled (%s): %d instances, nq=%d, nbody=%d, %.2f ms.",
			reason, (int64_t)bindings.size(), (int64_t)m->nq, (int64_t)m->nbody, last_compile_msec));

	for (MujocoModel3D *node : failed) {
		if (node) {
			node->_mj_compiled(nullptr);
		}
	}
	for (MujocoModel3D *node : order) {
		if (!node) {
			continue; // freed while compiling
		}
		if (InstanceBinding *b = binding_for(node)) {
			node->_mj_compiled(b);
		}
	}
	if (!editor && settings.proxies) {
		_create_proxies();
	}
	write_back();
	_emit_compiled(true, last_error);
}

void MujocoWorldState::_publish_problems(const std::unordered_map<MujocoModel3D *, PackedStringArray> &p_problems) {
	for (MujocoModel3D *node : instances) {
		auto it = p_problems.find(node);
		node->_set_compile_problems(it != p_problems.end() ? it->second : PackedStringArray());
	}
}

void MujocoWorldState::_emit_compiled(bool p_ok, const String &p_message) {
	if (!world_node) {
		return;
	}
	if (p_ok) {
		world_node->emit_signal("compiled");
	} else {
		world_node->emit_signal("compile_failed", p_message);
	}
}

void MujocoWorldState::apply_initial_state(InstanceBinding &b, const String &p_keyframe, bool p_zero_velocity) {
	ERR_FAIL_COND(!m || !d || !b.ref);
	const mjModel *ref = b.ref;
	int key = -1;
	if (!p_keyframe.is_empty()) {
		key = mj_name2id(ref, mjOBJ_KEY, p_keyframe.utf8().get_data());
		if (key < 0) {
			UtilityFunctions::push_warning(vformat("MuJoCo: instance '%s' has no keyframe '%s'.", b.node ? String(b.node->get_name()) : String(), p_keyframe));
		}
	}
	const mjtNum *q = key >= 0 ? ref->key_qpos + (int64_t)key * ref->nq : ref->qpos0;
	const mjtNum *v = key >= 0 ? ref->key_qvel + (int64_t)key * ref->nv : nullptr;
	for (int64_t j = 0; j < ref->njnt; j++) {
		int w = b.joint[j];
		if (w < 0) {
			continue;
		}
		int type = ref->jnt_type[j];
		int ra = ref->jnt_qposadr[j];
		int wa = m->jnt_qposadr[w];
		int rd = ref->jnt_dofadr[j];
		int wd = m->jnt_dofadr[w];
		bool free_root = type == mjJNT_FREE && ref->body_parentid[ref->jnt_bodyid[j]] == 0 && b.parent < 0;
		if (free_root) {
			b.frame.apply_point(q + ra, d->qpos + wa);
			mju_mulQuat(d->qpos + wa + 3, b.frame.quat, q + ra + 3);
			mju_normalize4(d->qpos + wa + 3);
		} else {
			mju_copy(d->qpos + wa, q + ra, joint_qpos_size(type));
		}
		if (v) {
			if (free_root) {
				b.frame.apply_vector(v + rd, d->qvel + wd); // linear: world frame
				mju_copy3(d->qvel + wd + 3, v + rd + 3); // angular: body frame
			} else {
				mju_copy(d->qvel + wd, v + rd, joint_dof_size(type));
			}
		} else if (p_zero_velocity) {
			mju_zero(d->qvel + wd, joint_dof_size(type));
		}
	}
	for (int64_t a = 0; a < ref->nu; a++) {
		int w = b.actuator[a];
		if (w < 0) {
			continue;
		}
		d->ctrl[w] = key >= 0 ? ref->key_ctrl[(int64_t)key * ref->nu + a] : 0.0;
		int ra = ref->actuator_actadr[a];
		int wa = m->actuator_actadr[w];
		if (ra >= 0 && wa >= 0) {
			for (int k = 0; k < ref->actuator_actnum[a]; k++) {
				d->act[wa + k] = key >= 0 ? ref->key_act[(int64_t)key * ref->na + ra + k] : 0.0;
			}
		}
	}
	for (int64_t i = 1; i < ref->nbody; i++) {
		int rm = ref->body_mocapid[i];
		int wb = b.body[i];
		if (rm < 0 || wb < 0 || m->body_mocapid[wb] < 0) {
			continue;
		}
		int wm = m->body_mocapid[wb];
		const mjtNum *p = key >= 0 ? ref->key_mpos + (int64_t)key * 3 * ref->nmocap + 3 * rm : ref->body_pos + 3 * i;
		const mjtNum *qq = key >= 0 ? ref->key_mquat + (int64_t)key * 4 * ref->nmocap + 4 * rm : ref->body_quat + 4 * i;
		if (ref->body_parentid[i] == 0) {
			b.frame.apply_point(p, d->mocap_pos + 3 * wm);
			mju_mulQuat(d->mocap_quat + 4 * wm, b.frame.quat, qq);
		} else {
			mju_copy3(d->mocap_pos + 3 * wm, p);
			mju_copy4(d->mocap_quat + 4 * wm, qq);
		}
	}

	// initial_joint_positions (SPEC §5.2), applied after the keyframe.
	if (b.node) {
		Dictionary ijp = b.node->get_initial_joint_positions();
		Array names = ijp.keys();
		for (int i = 0; i < names.size(); i++) {
			String name = names[i];
			int rj = mj_name2id(ref, mjOBJ_JOINT, name.utf8().get_data());
			if (rj < 0 || b.joint[rj] < 0) {
				UtilityFunctions::push_warning(vformat("MuJoCo: initial_joint_positions of '%s' names unknown joint '%s'.", b.node->get_name(), name));
				continue;
			}
			int wa = m->jnt_qposadr[b.joint[rj]];
			Variant value = ijp[name];
			int type = ref->jnt_type[rj];
			if (type == mjJNT_HINGE || type == mjJNT_SLIDE) {
				d->qpos[wa] = (double)value;
			} else if (type == mjJNT_BALL && value.get_type() == Variant::QUATERNION) {
				quat_to_mj((Quaternion)value, d->qpos + wa);
			} else if (type == mjJNT_FREE && value.get_type() == Variant::TRANSFORM3D) {
				Frame f = b.frame.mul(Frame::from_transform((Transform3D)value));
				mju_copy3(d->qpos + wa, f.pos);
				mju_copy4(d->qpos + wa + 3, f.quat);
			} else {
				UtilityFunctions::push_warning(vformat("MuJoCo: initial_joint_positions['%s'] has the wrong type for its joint.", name));
			}
		}
		// initial_controls (SPEC §5.2), applied after the keyframe's controls.
		Dictionary ic = b.node->get_initial_controls();
		Array cnames = ic.keys();
		for (int i = 0; i < cnames.size(); i++) {
			String name = cnames[i];
			int ru = mj_name2id(ref, mjOBJ_ACTUATOR, name.utf8().get_data());
			if (ru < 0 || b.actuator[ru] < 0) {
				UtilityFunctions::push_warning(vformat("MuJoCo: initial_controls of '%s' names unknown actuator '%s'.", b.node->get_name(), name));
				continue;
			}
			d->ctrl[b.actuator[ru]] = (double)ic[name];
		}
	}
}

void MujocoWorldState::teleport_instance(InstanceBinding &b, const Transform3D &p_transform) {
	ERR_FAIL_COND(!m || !d);
	Frame target = Frame::from_transform(p_transform).mul(up_axis_frame(b.node->get_up_axis()));
	Frame delta = target.mul(b.frame.inverse());
	const mjModel *ref = b.ref;
	for (int64_t j = 0; j < ref->njnt; j++) {
		int w = b.joint[j];
		if (w < 0 || ref->jnt_type[j] != mjJNT_FREE || ref->body_parentid[ref->jnt_bodyid[j]] != 0) {
			continue;
		}
		mjtNum *qp = d->qpos + m->jnt_qposadr[w];
		mjtNum np[3], nq[4];
		delta.apply_point(qp, np);
		mju_mulQuat(nq, delta.quat, qp + 3);
		mju_normalize4(nq);
		mju_copy3(qp, np);
		mju_copy4(qp + 3, nq);
		mju_zero(d->qvel + m->jnt_dofadr[w], 6);
	}
	b.pending_move = true; // welded roots follow (applied below)
	_apply_moves(false);
	forward();
}

void MujocoWorldState::_apply_moves(bool p_editor) {
	if (!m || !d) {
		return;
	}
	bool any = false;
	for (size_t bi = 0; bi < bindings.size(); bi++) {
		InstanceBinding &b = bindings[bi];
		if (!b.pending_move || !b.node) {
			continue;
		}
		b.pending_move = false;
		Frame f;
		if (b.parent < 0) {
			f = Frame::from_transform(b.node->get_global_transform()).mul(up_axis_frame(b.node->get_up_axis()));
		} else {
			if (!_nested_frame(b, f)) {
				continue;
			}
			if (b.attached_to_world_body) {
				f = bindings[b.parent].frame.mul(f);
			}
		}
		// Nested instances are notified each time their attachment follows its body; only a
		// changed attachment frame moves them.
		if (f.equals(b.frame)) {
			continue;
		}
		any = true;
		b.frame = f;
		for (const InstanceBinding::Local &l : b.welded_roots) {
			b.frame.apply_point(l.pos, m->body_pos + 3 * l.world_id);
			mju_mulQuat(m->body_quat + 4 * l.world_id, b.frame.quat, l.quat);
		}
		for (const InstanceBinding::Local &l : b.world_geoms) {
			b.frame.apply_point(l.pos, m->geom_pos + 3 * l.world_id);
			mju_mulQuat(m->geom_quat + 4 * l.world_id, b.frame.quat, l.quat);
			m->geom_sameframe[l.world_id] = mjSAMEFRAME_NONE; // else MuJoCo ignores the new pose
		}
		for (const InstanceBinding::Local &l : b.world_sites) {
			b.frame.apply_point(l.pos, m->site_pos + 3 * l.world_id);
			mju_mulQuat(m->site_quat + 4 * l.world_id, b.frame.quat, l.quat);
			m->site_sameframe[l.world_id] = mjSAMEFRAME_NONE;
		}
		if (p_editor) {
			// The editor never steps: free-floating roots follow the node too (SPEC §9.3).
			apply_initial_state(b, b.node->get_keyframe(), true);
		}
		// Instances attached to this one's world body follow it.
		for (size_t ci = bi + 1; ci < bindings.size(); ci++) {
			if (bindings[ci].parent == (int)bi && bindings[ci].attached_to_world_body) {
				bindings[ci].pending_move = true;
			}
		}
	}
	if (any && p_editor) {
		_forward_main();
	}
}

void MujocoWorldState::forward() {
	if (m && d && !in_step && !g_step_data) {
		_forward_main();
		if (d_back && state_dirty) {
			// A state write from the main thread (threaded mode): the simulation continues from it.
			wait_step();
			mj_copyData(d_back, m, d);
			state_dirty = false;
		}
	}
}

void MujocoWorldState::physics_tick(double p_delta) {
	uint64_t t_tick = Time::get_singleton()->get_ticks_usec();
	_physics_tick(p_delta);
	last_tick_usec = (double)(Time::get_singleton()->get_ticks_usec() - t_tick);
}

void MujocoWorldState::_physics_tick(double p_delta) {
	last_tick_delta = p_delta;
	poll_static();
	if (!ensure_compiled()) {
		return;
	}
	_report_pending();
	if (settings.step_mode != 0 || !_should_step()) {
		return;
	}
	if (_use_threaded()) {
		_threaded_tick(p_delta);
		return;
	}
	if (d_back) {
		sync_threaded(); // threaded stepping turned off: continue from the latest state
		mj_deleteData(d_back);
		d_back = nullptr;
	}
	_process_pending_mirrors();
	_apply_moves(false);
	_adoption_pass();
	ticks++;

	// Substep accumulator (SPEC §7.1 point 4), in units of timesteps. The remainder is carried
	// exactly; the epsilon only absorbs rounding of p_delta / timestep (e.g. 7.9999999999).
	accumulator += p_delta / m->opt.timestep;
	double whole = std::floor(accumulator + 1e-9);
	accumulator -= whole;
	int n = (int)whole;
	if (n == 0 && !warned_short_tick && p_delta > 0.0) {
		warned_short_tick = true;
		UtilityFunctions::push_warning(vformat("MuJoCo: a physics tick (%.5f s) is shorter than the timestep (%.5f s); some ticks run no substep.",
				p_delta, m->opt.timestep));
	}
	_advance(n);
}

void MujocoWorldState::manual_step(int p_substeps) {
	if (!ensure_compiled()) {
		return;
	}
	_report_pending();
	if (halted) { // reported once, by simulation_error (D78)
		return;
	}
	_process_pending_mirrors();
	_apply_moves(false);
	_adoption_pass();
	ticks++;
	int n = p_substeps;
	if (n < 0) {
		// One tick's worth, through the accumulator, independent of Engine.time_scale (SPEC §7.7).
		accumulator += (1.0 / (double)Engine::get_singleton()->get_physics_ticks_per_second()) / m->opt.timestep;
		double whole = std::floor(accumulator + 1e-9);
		accumulator -= whole;
		n = (int)whole;
	}
	_advance(n);
}

// Substeps of one tick on p_data, guarded (D78): false if MuJoCo raised an error, whose message is
// then in step_error. Runs on the worker in threaded mode. New MuJoCo warnings go to warnings_new.
bool MujocoWorldState::_step_substeps(mjData *p_data, int p_substeps) {
	// The divergence warnings come with MuJoCo's automatic reset, which zeroes the counters before
	// counting the new one; zeroing them first makes every occurrence count (and log).
	int before[mjNWARNING];
	for (int k = 0; k < mjNWARNING; k++) {
		if (k == mjWARN_BADQPOS || k == mjWARN_BADQVEL || k == mjWARN_BADQACC) {
			p_data->warning[k].number = 0;
		}
		before[k] = p_data->warning[k].number;
	}
	const double dt = m->opt.timestep;
	bool ok = mj_guard([&]() {
		for (int i = 0; i < p_substeps; i++) {
			_place_mirrors(p_data, i * dt);
			mj_step(m, p_data);
			_accumulate_static_impulses(p_data);
		}
	});
	if (ok) {
		_place_mirrors(p_data, p_substeps * dt);
	} else {
		step_error = String::utf8(mj_guard_message());
	}
	for (int k = 0; k < mjNWARNING; k++) {
		int now = p_data->warning[k].number;
		warnings_new[k] += now >= before[k] ? now - before[k] : now; // lower: data was reset
	}
	return ok;
}

bool MujocoWorldState::_forward_guarded(mjData *p_data) {
	if (mj_guard([&]() { mj_forward(m, p_data); })) {
		return true;
	}
	step_error = String::utf8(mj_guard_message());
	return false;
}

// After a tick, on the main thread with the worker joined: a MuJoCo error halts the world and a
// divergence (MuJoCo's own reset to qpos0) restarts it from the instances' initial states; both
// emit signals. True if the state was restarted.
bool MujocoWorldState::_report_step_problems() {
	bool failed = !step_error.is_empty();
	bool diverged = warnings_new[mjWARN_BADQPOS] || warnings_new[mjWARN_BADQVEL] || warnings_new[mjWARN_BADQACC];
	if (failed) {
		halted = true;
		simulation_errors++;
		last_simulation_error = step_error;
		step_error = String();
		UtilityFunctions::push_error("MuJoCo error: ", last_simulation_error,
				"\nThe MuJoCo world was reset to its initial state and halted; MujocoWorld.reset() resumes it.");
	}
	if (failed || diverged) {
		_restart_from_initial_state();
	}
	int counts[mjNWARNING];
	for (int k = 0; k < mjNWARNING; k++) {
		counts[k] = warnings_new[k];
		warnings_total[k] += counts[k];
		warnings_new[k] = 0;
	}
	if (world_node) {
		for (int k = 0; k < mjNWARNING; k++) {
			if (counts[k] > 0) {
				world_node->emit_signal("simulation_warning", k, counts[k]);
			}
		}
		if (failed) {
			world_node->emit_signal("simulation_error", last_simulation_error);
		}
	}
	return failed || diverged;
}

// Every instance back to its keyframe or initial joint positions, adopted bodies handed back to
// Godot and coupling ended: the state after a compile. MuJoCo's own reset (qpos0) ignores
// instance placement and keyframes.
void MujocoWorldState::_restart_from_initial_state() {
	if (!m || !d) {
		return;
	}
	_uncouple_all();
	while (!adopted.empty()) {
		_release_index(adopted.size() - 1, true);
	}
	double t = d->time;
	mj_resetData(m, d);
	for (InstanceBinding &b : bindings) {
		if (b.node) {
			apply_initial_state(b, b.node->get_keyframe(), true);
		}
	}
	d->time = t;
	if (!_forward_guarded(d)) {
		step_error = String(); // already halted for this error; the state is reset regardless
	}
	if (d_back) {
		mj_copyData(d_back, m, d);
	}
}

void MujocoWorldState::resume() {
	halted = false;
}

// mj_forward on the main thread outside a tick (state writes, moves, compiles), guarded. A failure
// is reported by the next physics tick; the editor doesn't tick, so it's logged there at once.
void MujocoWorldState::_forward_main() {
	if (mj_guard([&]() { mj_forward(m, d); })) {
		return;
	}
	String msg = String::utf8(mj_guard_message());
	if (Engine::get_singleton()->is_editor_hint()) {
		UtilityFunctions::push_error("MuJoCo error: ", msg);
	} else if (forward_error.is_empty()) {
		forward_error = msg;
	}
}

void MujocoWorldState::_report_pending() {
	if (forward_error.is_empty()) {
		return;
	}
	wait_step();
	if (step_error.is_empty()) {
		step_error = forward_error;
	}
	forward_error = String();
	_report_step_problems();
	write_back();
}

void MujocoWorldState::_advance(int p_substeps) {
	_update_gravity();
	uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	in_step = true;
	MujocoWorldState *prev = g_stepping;
	mjData *prev_data = g_step_data;
	g_stepping = this;
	g_step_data = d;
	_read_mirrors();
	_couple_begin(d);
	bool ok = _step_substeps(d, p_substeps);
	g_stepping = prev;
	g_step_data = prev_data;
	in_step = false;
	if (constants_pending) {
		constants_pending = false;
		refresh_model_constants(m, nullptr);
	}
	// After mj_step, positions and sensors describe the start of the last substep. Recompute
	// them for the integrated state so write-back, handles and sensors agree with qpos (SPEC
	// §7.1 point 5). mj_forward doesn't change the state or the warm start, and controllers
	// don't run in it, so the trajectory is unaffected.
	if (ok && p_substeps > 0) {
		_forward_guarded(d);
	}
	bool restarted = _report_step_problems();
	_couple_end(d, restarted ? 0 : p_substeps);
	_drive_adopted();
	// Applied forces act for one tick, like RigidBody3D.apply_force (SPEC §5.4).
	mju_zero(d->xfrc_applied, 6 * m->nbody);
	mju_zero(d->qfrc_applied, m->nv);
	last_step_usec = (double)(Time::get_singleton()->get_ticks_usec() - t0);
	last_substeps = p_substeps;
	substeps_total += p_substeps;

	uint64_t t_sync = Time::get_singleton()->get_ticks_usec();
	write_back();
	_update_contacts();
	last_sync_usec = (double)(Time::get_singleton()->get_ticks_usec() - t_sync);
	update_debug_draw();
	if (world_node) {
		world_node->emit_signal("stepped", d->time);
	}
}

void MujocoWorldState::poll_static() {
	// Godot has no transform-changed signal for nodes we don't own; comparing the few shared
	// bodies' transforms and layers each tick is cheap (DECISIONS.md D30).
	// While a compile is in flight it already captured the scene; changes made meanwhile are found
	// against the new snapshot once it's swapped in.
	if (dirty || job.active) {
		return;
	}
	for (const StaticWatch &w : static_watched) {
		if (static_watch_changed(w)) {
			mark_dirty("shared static body changed");
			return;
		}
	}
	// Mirrors whose layers or shapes changed are re-assigned from the pool; freed ones released.
	for (size_t i = 0; i < mirrors.size();) {
		CollisionObject3D *co = Object::cast_to<CollisionObject3D>(ObjectDB::get_instance(mirrors[i].node));
		if (!co || !co->is_inside_tree()) {
			_release_mirror(i);
			continue;
		}
		int shapes = 0;
		for (int c = 0; c < co->get_child_count(); c++) {
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(co->get_child(c));
			shapes += (cs && !cs->is_disabled() && cs->get_shape().is_valid()) ? 1 : 0;
		}
		if (co->get_collision_layer() != mirrors[i].layer || co->get_collision_mask() != mirrors[i].mask || shapes != mirrors[i].shape_count) {
			mirror_node_added(co);
		}
		i++;
	}
}

// Proxies (SPEC §7.2): one kinematic body per MuJoCo body with collision geoms, in the World3D's
// physics space, moved through PhysicsServer3D (never through nodes).
void MujocoWorldState::_create_proxies() {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	World3D *w = Object::cast_to<World3D>(ObjectDB::get_instance(ObjectID(world_id)));
	if (!ps || !w || !m) {
		return;
	}
	RID space = w->get_space();
	const Basis y_to_z = Basis(Vector3(1, 0, 0), Math::PI / 2.0);
	for (InstanceBinding &b : bindings) {
		if (!b.node) {
			continue;
		}
		// Body 0: the instance's static geoms (on MuJoCo's world body), as one proxy at the origin.
		for (int64_t rb = 0; rb < b.ref->nbody; rb++) {
			int wb = rb == 0 ? 0 : b.body[rb];
			if (rb > 0 && wb <= 0) {
				continue;
			}
			std::vector<int> geom_list;
			if (rb == 0) {
				for (const InstanceBinding::Local &l : b.world_geoms) {
					geom_list.push_back(l.world_id);
				}
			} else {
				for (int g = m->body_geomadr[wb]; g >= 0 && g < m->body_geomadr[wb] + m->body_geomnum[wb]; g++) {
					geom_list.push_back(g);
				}
			}
			Proxy p;
			auto track = [&](int g, const Transform3D &local) {
				if (rb == 0) {
					p.world_shapes.push_back({ g, xform_from_quat(m->geom_pos + 3 * g, m->geom_quat + 4 * g).affine_inverse() * local });
				}
			};
			uint32_t layer = 0, mask = 0;
			bool world_only = false; // planes and height fields: the proxy is a static body
			auto ensure_body = [&]() {
				if (!p.body.is_valid()) {
					p.body = ps->body_create();
					ps->body_set_mode(p.body, PhysicsServer3D::BODY_MODE_KINEMATIC);
					ps->body_set_space(p.body, space);
				}
			};
			for (int g : geom_list) {
				if (m->geom_contype[g] == 0 && m->geom_conaffinity[g] == 0) {
					continue;
				}
				const mjtNum *sz = m->geom_size + 3 * g;
				Transform3D local = xform_from_quat(m->geom_pos + 3 * g, m->geom_quat + 4 * g);
				RID shape;
				switch (m->geom_type[g]) {
					case mjGEOM_BOX:
						shape = ps->box_shape_create();
						ps->shape_set_data(shape, Vector3(sz[0], sz[1], sz[2]));
						break;
					case mjGEOM_SPHERE:
						shape = ps->sphere_shape_create();
						ps->shape_set_data(shape, sz[0]);
						break;
					case mjGEOM_CAPSULE: {
						shape = ps->capsule_shape_create();
						Dictionary dd;
						dd["radius"] = sz[0];
						dd["height"] = 2 * (sz[1] + sz[0]); // Godot's height includes the caps
						ps->shape_set_data(shape, dd);
						local.basis = local.basis * y_to_z;
					} break;
					case mjGEOM_CYLINDER: {
						shape = ps->cylinder_shape_create();
						Dictionary dd;
						dd["radius"] = sz[0];
						dd["height"] = 2 * sz[1];
						ps->shape_set_data(shape, dd);
						local.basis = local.basis * y_to_z;
					} break;
					case mjGEOM_ELLIPSOID: {
						PackedVector3Array pts;
						for (int i = 0; i <= 8; i++) {
							double th = Math::PI * i / 8.0;
							for (int j = 0; j < 16; j++) {
								double ph = 2 * Math::PI * j / 16.0;
								pts.push_back(Vector3(sz[0] * sin(th) * cos(ph), sz[1] * sin(th) * sin(ph), sz[2] * cos(th)));
							}
						}
						shape = ps->convex_polygon_shape_create();
						ps->shape_set_data(shape, pts);
					} break;
					case mjGEOM_MESH: {
						int mid = m->geom_dataid[g];
						if (mid < 0) {
							continue;
						}
						// Cached across recompiles and shared by instances of one model; built from
						// MuJoCo's own convex hull (mesh_graph), so Godot hulls a few dozen points.
						String mesh_name = mj_name(m, mjOBJ_MESH, mid).trim_prefix(b.prefix);
						String key = b.model->get_vfs_prefix() + itos((int64_t)b.model->get_revision()) + "/" + mesh_name;
						if (RID *cached = proxy_shape_cache.getptr(key)) {
							ensure_body();
							ps->body_add_shape(p.body, *cached, local);
							track(g, local);
							layer |= (uint32_t)m->geom_contype[g];
							mask |= (uint32_t)m->geom_conaffinity[g];
							continue;
						}
						PackedVector3Array pts;
						const float *v = m->mesh_vert + 3 * m->mesh_vertadr[mid];
						int gadr = m->mesh_graphadr[mid];
						if (gadr >= 0) {
							const int *graph = m->mesh_graph + gadr;
							int numvert = graph[0];
							const int *globalid = graph + 2 + numvert;
							for (int i = 0; i < numvert; i++) {
								const float *q = v + 3 * globalid[i];
								pts.push_back(Vector3(q[0], q[1], q[2]));
							}
						} else {
							for (int i = 0; i < m->mesh_vertnum[mid]; i++) {
								pts.push_back(Vector3(v[3 * i], v[3 * i + 1], v[3 * i + 2]));
							}
						}
						RID cached = ps->convex_polygon_shape_create();
						ps->shape_set_data(cached, pts);
						proxy_shape_cache[key] = cached;
						ensure_body();
						ps->body_add_shape(p.body, cached, local);
						track(g, local);
						layer |= (uint32_t)m->geom_contype[g];
						mask |= (uint32_t)m->geom_conaffinity[g];
						continue;
					}
					case mjGEOM_PLANE: {
						// MuJoCo planes collide as infinite planes whatever their size; Godot's
						// world boundary is the same. Only static MuJoCo bodies can hold planes.
						shape = ps->world_boundary_shape_create();
						ps->shape_set_data(shape, Plane(Vector3(0, 0, 1), 0));
						world_only = true;
					} break;
					case mjGEOM_HFIELD: {
						int hid = m->geom_dataid[g];
						if (hid < 0) {
							continue;
						}
						// The top surface as triangles (D66). A HeightMapShape3D would need a non-uniform
						// scale for MuJoCo's cell size, which the physics engines handle inconsistently.
						Dictionary dd;
						dd["faces"] = hfield_faces(m, hid);
						dd["backface_collision"] = false;
						shape = ps->concave_polygon_shape_create();
						ps->shape_set_data(shape, dd);
						world_only = true;
					} break;
					default:
						continue; // SDFs aren't represented in Godot
				}
				ensure_body();
				ps->body_add_shape(p.body, shape, local);
				track(g, local);
				p.shapes.push_back(shape);
				layer |= (uint32_t)m->geom_contype[g];
				mask |= (uint32_t)m->geom_conaffinity[g];
			}
			if (!p.body.is_valid()) {
				continue;
			}
			if (world_only) {
				// Engines limit world boundaries and triangle meshes on moving bodies; MuJoCo only
				// allows planes and height fields on static bodies, which move only by teleporting.
				ps->body_set_mode(p.body, PhysicsServer3D::BODY_MODE_STATIC);
			}
			ps->body_set_collision_layer(p.body, layer);
			ps->body_set_collision_mask(p.body, mask);
			p.world_body = wb;
			if (rb == 0) {
				// Queries report the instance node for its static geometry.
				ps->body_attach_object_instance_id(p.body, b.node->get_instance_id());
				ps->body_set_state(p.body, PhysicsServer3D::BODY_STATE_TRANSFORM, Transform3D());
			} else {
				// Queries report the body's handle as the collider (SPEC §7.2).
				p.handle = b.node->body(String::utf8(mj_id2name(b.ref, mjOBJ_BODY, (int)rb)));
				ps->body_attach_object_instance_id(p.body, p.handle->get_instance_id());
				ps->body_set_state(p.body, PhysicsServer3D::BODY_STATE_TRANSFORM, xform_from_mat(d->xpos + 3 * wb, d->xmat + 9 * wb));
			}
			proxies.push_back(p);
		}
	}
	// Flexes (D67): one kinematic body each, holding the flex's surface as a triangle mesh that is
	// rebuilt every tick (cloth both-sided). Godot bodies collide with it as with an infinitely
	// heavy, moving surface; coupled bodies collide with the flex in MuJoCo instead.
	for (int f = 0; f < m->nflex; f++) {
		if (!m->flex_contype[f] && !m->flex_conaffinity[f]) {
			continue;
		}
		PackedVector3Array faces;
		if (!flex_triangles(m, d, f, faces, nullptr)) {
			continue;
		}
		Proxy p;
		p.flex = f;
		p.backface = m->flex_dim[f] == 2;
		p.body = ps->body_create();
		ps->body_set_mode(p.body, PhysicsServer3D::BODY_MODE_KINEMATIC);
		ps->body_set_space(p.body, space);
		RID shape = ps->concave_polygon_shape_create();
		Dictionary dd;
		dd["faces"] = faces;
		dd["backface_collision"] = p.backface;
		ps->shape_set_data(shape, dd);
		ps->body_add_shape(p.body, shape);
		p.shapes.push_back(shape);
		ps->body_set_collision_layer(p.body, (uint32_t)m->flex_contype[f]);
		ps->body_set_collision_mask(p.body, (uint32_t)m->flex_conaffinity[f]);
		// Queries report the instance owning the flex's vertex bodies.
		for (int v = m->flex_vertadr[f]; v < m->flex_vertadr[f] + m->flex_vertnum[f]; v++) {
			int vb = m->flex_vertbodyid[v];
			int owner = vb > 0 && vb < (int)body_owner.size() ? body_owner[vb] : -1;
			if (owner >= 0 && bindings[owner].node) {
				ps->body_attach_object_instance_id(p.body, bindings[owner].node->get_instance_id());
				break;
			}
		}
		ps->body_set_state(p.body, PhysicsServer3D::BODY_STATE_TRANSFORM, Transform3D());
		proxies.push_back(p);
	}
}

void MujocoWorldState::_free_proxies() {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (ps) {
		for (Proxy &p : proxies) {
			ps->free_rid(p.body);
			for (RID &sh : p.shapes) {
				ps->free_rid(sh);
			}
		}
	}
	proxies.clear();
}

void MujocoWorldState::_update_proxies() {
	if (proxies.empty() || !d) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PackedVector3Array faces;
	for (Proxy &p : proxies) {
		if (p.flex >= 0) {
			if (flex_triangles(m, d, p.flex, faces, nullptr) && !p.shapes.empty()) {
				Dictionary dd;
				dd["faces"] = faces;
				dd["backface_collision"] = p.backface;
				ps->shape_set_data(p.shapes[0], dd);
			}
			continue;
		}
		if (p.world_body == 0) {
			for (size_t i = 0; i < p.world_shapes.size(); i++) {
				const Proxy::WorldShape &ws = p.world_shapes[i];
				ps->body_set_shape_transform(p.body, (int)i, xform_from_quat(m->geom_pos + 3 * ws.geom, m->geom_quat + 4 * ws.geom) * ws.rel);
			}
			continue;
		}
		ps->body_set_state(p.body, PhysicsServer3D::BODY_STATE_TRANSFORM, xform_from_mat(d->xpos + 3 * p.world_body, d->xmat + 9 * p.world_body));
	}
}

// Exact ray query against MuJoCo's geoms with mj_ray (D70). Proxies are approximations (convex
// hulls), so Godot's raycasts aren't exact on MuJoCo geometry; this is.
Dictionary MujocoWorldState::cast_ray(const Vector3 &p_from, const Vector3 &p_to, bool p_include_static, const Ref<MujocoBody> &p_exclude, int p_groups) {
	Dictionary out;
	if (!m || !d) {
		return out;
	}
	if (!g_step_data) {
		sync_threaded(); // the latest state; inside a controller, the stepping data below
	}
	const mjData *dd = data_for_caller();
	mjtNum pnt[3], vec[3], normal[3];
	vec_to_mj(p_from, pnt);
	vec_to_mj(p_to - p_from, vec);
	if (mju_norm3(vec) <= 0) {
		return out;
	}
	mjtByte groups[mjNGROUP];
	for (int i = 0; i < mjNGROUP; i++) {
		groups[i] = (p_groups >> i) & 1;
	}
	int exclude = -1;
	if (p_exclude.is_valid()) {
		if (MujocoModel3D *inst = p_exclude->get_instance()) {
			if (InstanceBinding *b = binding_for(inst)) {
				int rb = mj_name2id(b->ref, mjOBJ_BODY, p_exclude->get_name().utf8().get_data());
				exclude = rb >= 0 && rb < (int)b->body.size() ? b->body[rb] : -1;
			}
		}
	}
	int geom = -1;
	mjtNum x = mj_ray(m, dd, pnt, vec, groups, p_include_static ? 1 : 0, exclude, &geom, normal);
	if (x < 0 || x > 1 || geom < 0) {
		return out; // beyond the segment's end
	}
	out["position"] = p_from + (p_to - p_from) * (real_t)x;
	out["normal"] = vec_from_mj(normal);
	out["distance"] = x * mju_norm3(vec);
	int wb = m->geom_bodyid[geom];
	Variant collider, body_handle, geom_handle;
	int owner = geom < (int)geom_owner.size() ? geom_owner[geom] : -1;
	if (owner >= 0 && bindings[owner].node) {
		InstanceBinding &b = bindings[owner];
		collider = b.node;
		String bname = mj_name(m, mjOBJ_BODY, wb);
		if (wb > 0 && bname.begins_with(b.prefix)) {
			body_handle = b.node->body(bname.substr(b.prefix.length()));
		}
		String gname = mj_name(m, mjOBJ_GEOM, geom);
		if (!gname.is_empty() && gname.begins_with(b.prefix)) {
			geom_handle = b.node->geom(gname.substr(b.prefix.length()));
		}
	} else if (geom < (int)geom_static.size() && geom_static[geom].is_valid()) {
		collider = ObjectDB::get_instance(geom_static[geom]);
	} else {
		// Godot bodies represented in MuJoCo: mirrors, adopted and coupled bodies.
		ObjectID node;
		for (const Mirror &mi : mirrors) {
			if (std::find(mi.geoms.begin(), mi.geoms.end(), geom) != mi.geoms.end()) {
				node = mi.node;
			}
		}
		for (const Adopted &a : adopted) {
			if (a.slot >= 0 && adopt_slots[a.slot].body == wb) {
				node = a.node;
			}
		}
		for (const Coupled &c : coupled) {
			if (c.slot >= 0 && couple_slots[c.slot].body == wb) {
				node = c.node;
			}
		}
		if (node.is_valid()) {
			collider = ObjectDB::get_instance(node);
		}
	}
	out["collider"] = collider;
	out["body"] = body_handle;
	out["geom"] = geom_handle;
	return out;
}

Array MujocoWorldState::get_contact_pairs() const {
	Array out;
	if (!m || !d) {
		return out;
	}
	for (int64_t i = 0; i < d->ncon; i++) {
		const mjContact &c = d->contact[i];
		if (c.geom[0] < 0 || c.geom[1] < 0) {
			continue;
		}
		Dictionary e;
		e["geom1"] = mj_name(m, mjOBJ_GEOM, c.geom[0]);
		e["geom2"] = mj_name(m, mjOBJ_GEOM, c.geom[1]);
		e["body1"] = mj_name(m, mjOBJ_BODY, m->geom_bodyid[c.geom[0]]);
		e["body2"] = mj_name(m, mjOBJ_BODY, m->geom_bodyid[c.geom[1]]);
		e["dist"] = c.dist;
		out.push_back(e);
	}
	return out;
}

void MujocoWorldState::_update_contacts() {
	if (monitored.is_empty()) {
		return;
	}
	Vector<Ref<MujocoBody>> list = monitored;
	for (Ref<MujocoBody> &h : list) {
		h->_update_contacts(this);
	}
}

void MujocoWorldState::editor_process() {
	poll_static();
	if (dirty) {
		uint64_t now = Time::get_singleton()->get_ticks_usec();
		if (now - dirty_since_usec < 250000) {
			return; // debounce (SPEC §9.3)
		}
		_compile();
		return;
	}
	bool pending = false;
	for (const InstanceBinding &b : bindings) {
		pending = pending || b.pending_move;
	}
	if (pending) {
		_apply_moves(true);
		write_back();
	}
	update_debug_draw(); // gizmo-like drawing in the editor (SPEC §9.1)
}

void MujocoWorldState::write_back() {
	if (!m || !d) {
		return;
	}
	for (InstanceBinding &b : bindings) {
		if (b.node) {
			b.node->_mj_write_back(b);
		}
	}
	_update_proxies();
}

Error MujocoWorldState::save_mjcf(const String &p_path) {
	ERR_FAIL_COND_V_MSG(!ensure_compiled(true) || !root, ERR_UNCONFIGURED, "MuJoCo world has no compiled model.");
	String abs = ProjectSettings::get_singleton()->globalize_path(p_path);
	String dir = abs.get_base_dir();
	DirAccess::make_dir_recursive_absolute(dir);
	char err[1024] = "";
	// Without the integration's internal bodies (pool spares, adoption and coupling slots, and their
	// exclude pairs): the file is the user's world, for MuJoCo's own tools.
	mjSpec *copy = mj_copySpec(root);
	ERR_FAIL_NULL_V_MSG(copy, ERR_CANT_CREATE, "save_mjcf: could not copy the world spec.");
	auto internal = [](const char *p_name) {
		String n = String::utf8(p_name ? p_name : "");
		return n.begins_with("__pool/") || n.begins_with("__adopt/") || n.begins_with("__couple/");
	};
	std::vector<mjsElement *> doomed;
	for (mjsElement *e = mjs_firstElement(copy, mjOBJ_EXCLUDE); e; e = mjs_nextElement(copy, e)) {
		mjsExclude *x = mjs_asExclude(e);
		if (internal(mjs_getString(x->bodyname1)) || internal(mjs_getString(x->bodyname2))) {
			doomed.push_back(e);
		}
	}
	for (mjsElement *e = mjs_firstElement(copy, mjOBJ_BODY); e; e = mjs_nextElement(copy, e)) {
		if (internal(mjs_getString(mjs_getName(e)))) {
			doomed.push_back(e);
		}
	}
	for (mjsElement *e : doomed) {
		mjs_delete(copy, e);
	}
	mjModel *cm = mj_compile(copy, &vfs);
	int saved = cm ? mj_saveXML(copy, abs.utf8().get_data(), err, sizeof(err)) : -1;
	String compile_err = cm ? String() : String::utf8(mjs_getError(copy));
	if (cm) {
		mj_deleteModel(cm);
	}
	mj_deleteSpec(copy);
	if (saved != 0) {
		ERR_FAIL_V_MSG(ERR_FILE_CANT_WRITE, "save_mjcf: " + (compile_err.is_empty() ? String::utf8(err) : compile_err));
	}
	// The saved file references the models' files by their world VFS names; write them alongside.
	HashMap<String, bool> written;
	for (const InstanceBinding &b : bindings) {
		String prefix = b.model->get_vfs_prefix();
		if (written.has(prefix)) {
			continue;
		}
		written[prefix] = true;
		Dictionary files = b.model->get_files();
		Array keys = files.keys();
		for (int i = 0; i < keys.size(); i++) {
			String path = dir.path_join(prefix + String(keys[i]));
			DirAccess::make_dir_recursive_absolute(path.get_base_dir());
			Ref<FileAccess> f = FileAccess::open(path, FileAccess::WRITE);
			ERR_FAIL_COND_V_MSG(f.is_null(), ERR_FILE_CANT_WRITE, "save_mjcf: cannot write " + path);
			f->store_buffer(files[keys[i]]);
		}
	}
	return OK;
}

// ---------------------------------------------------------------------------------------------
// State (SPEC §5.5 save_state / load_state)

static const uint32_t STATE_MAGIC = 0x54534d47; // "GMST"
static const uint32_t STATE_VERSION = 1;

uint64_t MujocoWorldState::_signature() const {
	uint64_t h = 1469598103934665603ull;
	auto mix = [&](const void *p, size_t n) {
		const unsigned char *c = (const unsigned char *)p;
		for (size_t i = 0; i < n; i++) {
			h = (h ^ c[i]) * 1099511628211ull;
		}
	};
	int64_t sizes[] = { (int64_t)m->nq, (int64_t)m->nv, (int64_t)m->na, (int64_t)m->nu, (int64_t)m->nbody,
		(int64_t)m->njnt, (int64_t)m->ngeom, (int64_t)m->nmocap, (int64_t)m->nsensordata, (int64_t)m->nuserdata };
	mix(sizes, sizeof(sizes));
	mix(m->names, (size_t)m->nnames);
	return h;
}

struct StateHeader {
	uint32_t magic;
	uint32_t version;
	uint64_t signature;
	double accumulator;
	int64_t substeps_total;
	int64_t ticks;
	int64_t nstate;
};

PackedByteArray MujocoWorldState::save_state() {
	PackedByteArray out;
	ERR_FAIL_COND_V_MSG(!ensure_compiled(true), out, "save_state: the MuJoCo world isn't compiled.");
	sync_threaded();
	int n = mj_stateSize(m, mjSTATE_INTEGRATION);
	StateHeader h{ STATE_MAGIC, STATE_VERSION, _signature(), accumulator, substeps_total, ticks, n };
	out.resize(sizeof(StateHeader) + sizeof(mjtNum) * n);
	memcpy(out.ptrw(), &h, sizeof(h));
	mj_getState(m, d, (mjtNum *)(out.ptrw() + sizeof(h)), mjSTATE_INTEGRATION);
	return out;
}

Error MujocoWorldState::load_state(const PackedByteArray &p_state) {
	ERR_FAIL_COND_V_MSG(!ensure_compiled(true), ERR_UNCONFIGURED, "load_state: the MuJoCo world isn't compiled.");
	ERR_FAIL_COND_V_MSG(p_state.size() < (int64_t)sizeof(StateHeader), ERR_INVALID_DATA, "load_state: not a MuJoCo world state.");
	StateHeader h;
	memcpy(&h, p_state.ptr(), sizeof(h));
	ERR_FAIL_COND_V_MSG(h.magic != STATE_MAGIC || h.version != STATE_VERSION, ERR_INVALID_DATA, "load_state: not a MuJoCo world state.");
	ERR_FAIL_COND_V_MSG(h.signature != _signature(), ERR_INVALID_DATA, "load_state: the state belongs to a different compiled world.");
	int n = mj_stateSize(m, mjSTATE_INTEGRATION);
	ERR_FAIL_COND_V_MSG(h.nstate != n || p_state.size() != (int64_t)(sizeof(h) + sizeof(mjtNum) * n), ERR_INVALID_DATA,
			"load_state: the state belongs to a different compiled world.");
	begin_state_write();
	mj_setState(m, d, (const mjtNum *)(p_state.ptr() + sizeof(h)), mjSTATE_INTEGRATION);
	accumulator = h.accumulator;
	substeps_total = h.substeps_total;
	ticks = h.ticks;
	halted = false; // a loaded state resumes a halted world (D78)
	forward();
	write_back();
	return OK;
}

Dictionary MujocoWorldState::get_stats() const {
	Dictionary s;
	s["sim_time"] = d ? d->time : 0.0;
	s["ticks"] = ticks;
	s["substeps"] = last_substeps;
	s["substeps_total"] = substeps_total;
	s["step_time_usec"] = last_step_usec;
	s["sync_time_usec"] = last_sync_usec;
	s["tick_time_usec"] = last_tick_usec;
	s["compile_time_msec"] = last_compile_msec;
	s["recompiles"] = recompiles;
	s["background_compiles"] = background_compiles;
	s["compiling"] = job.active;
	s["contacts"] = d ? (int64_t)d->ncon : 0;
	s["solver_iterations"] = d ? d->solver_niter[0] : 0;
	s["adopted_bodies"] = 0;
	s["accumulator"] = accumulator;
	s["timestep"] = m ? m->opt.timestep : settings.timestep;
	s["gravity"] = m ? vec_from_mj(m->opt.gravity) : settings.gravity;
	s["instances"] = (int64_t)bindings.size();
	s["controllers"] = (int64_t)controllers.size();
	s["shared_static_geoms"] = static_geom_count;
	s["shared_static_bodies"] = (int64_t)static_watched.size();
	s["proxies"] = (int64_t)proxies.size();
	s["mirrors"] = (int64_t)mirrors.size();
	int64_t free_slots = 0;
	for (const PoolSlot &ps : mirror_slots) {
		free_slots += ps.used ? 0 : 1;
	}
	s["mirror_pool_free"] = free_slots;
	s["halted"] = halted;
	s["simulation_errors"] = simulation_errors;
	s["last_simulation_error"] = last_simulation_error;
	int64_t warnings = 0;
	for (int k = 0; k < mjNWARNING; k++) {
		warnings += warnings_total[k];
	}
	s["warnings"] = warnings;
	s["mirror_pool_assignments"] = pool_assignments;
	s["adopted"] = (int64_t)adopted.size();
	s["coupled"] = (int64_t)coupled.size();
	s["couplings"] = couplings;
	s["coupling_impulse"] = last_coupling_impulse;
	s["adoptions"] = adoptions;
	s["releases"] = releases;
	int64_t free_adopt = 0;
	for (const AdoptSlot &as : adopt_slots) {
		free_adopt += as.used ? 0 : 1;
	}
	s["adoption_slots_free"] = free_adopt;
	s["last_error"] = last_error;
	return s;
}

// ---------------------------------------------------------------------------------------------
// Server

MujocoServer *MujocoServer::singleton = nullptr;

void MujocoServer::create_singleton() {
	if (!singleton) {
		singleton = memnew(MujocoServer);
	}
}

void MujocoServer::free_singleton() {
	if (singleton) {
		memdelete(singleton);
		singleton = nullptr;
	}
}

MujocoServer::MujocoServer() {}

MujocoServer::~MujocoServer() {
	// No _remove_monitors() here: the server is freed when the extension unloads, after Godot has
	// freed Performance. The monitors are removed when the scene tree shuts down (_add_monitors).
	for (KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		delete kv.value;
	}
	worlds.clear();
}

void MujocoServer::connect_tree(SceneTree *p_tree) {
	if (!p_tree || p_tree == tree) {
		return;
	}
	tree = p_tree;
	// physics_frame is emitted before any node's _physics_process, and Godot's physics server
	// steps after the scene's physics callbacks (SPEC §7.1).
	tree->connect("physics_frame", callable_mp(this, &MujocoServer::_on_physics_frame));
	tree->connect("process_frame", callable_mp(this, &MujocoServer::_on_process_frame));
	// Shared static geometry follows bodies and shapes entering and leaving the tree (SPEC §6.4).
	tree->connect("node_added", callable_mp(this, &MujocoServer::_on_node_added));
	tree->connect("node_removed", callable_mp(this, &MujocoServer::_on_node_removed));
	_add_monitors();
}

// Godot debugger monitors (Debugger > Monitors > MuJoCo), summed over the worlds. Runtime only: the
// editor never steps.
static const struct {
	const char *id;
	const char *key;
	double scale;
	Performance::MonitorType type;
} MONITORS[] = {
	{ "MuJoCo/Tick", "tick_time_usec", 1e-6, Performance::MONITOR_TYPE_TIME },
	{ "MuJoCo/Step", "step_time_usec", 1e-6, Performance::MONITOR_TYPE_TIME },
	{ "MuJoCo/Sync", "sync_time_usec", 1e-6, Performance::MONITOR_TYPE_TIME },
	{ "MuJoCo/Contacts", "contacts", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Instances", "instances", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Mirrors", "mirrors", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Proxies", "proxies", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Adopted", "adopted", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Coupled", "coupled", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Recompiles", "recompiles", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Solver iterations", "solver_iterations", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Warnings", "warnings", 1, Performance::MONITOR_TYPE_QUANTITY },
	{ "MuJoCo/Errors", "simulation_errors", 1, Performance::MONITOR_TYPE_QUANTITY },
};

void MujocoServer::_add_monitors() {
	Performance *perf = Performance::get_singleton();
	if (monitors_added || !perf || Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	for (const auto &mon : MONITORS) {
		if (!perf->has_custom_monitor(mon.id)) {
			Array args;
			args.push_back(String(mon.key));
			args.push_back(mon.scale);
			perf->add_custom_monitor(mon.id, callable_mp(this, &MujocoServer::_monitor), args, mon.type);
		}
	}
	monitors_added = true;
	if (tree && tree->get_root()) {
		tree->get_root()->connect("tree_exiting", callable_mp(this, &MujocoServer::_remove_monitors), Object::CONNECT_ONE_SHOT);
	}
}

void MujocoServer::_remove_monitors() {
	Performance *perf = Performance::get_singleton();
	if (!monitors_added || !perf) {
		return;
	}
	for (const auto &mon : MONITORS) {
		if (perf->has_custom_monitor(mon.id)) {
			perf->remove_custom_monitor(mon.id);
		}
	}
	monitors_added = false;
}

double MujocoServer::_monitor(const String &p_key, double p_scale) const {
	double sum = 0.0;
	for (const KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		sum += (double)kv.value->get_stats().get(p_key, 0.0);
	}
	return sum * p_scale;
}

void MujocoServer::_on_static_shape_changed() {
	for (KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		kv.value->static_scene_changed();
	}
}

void MujocoServer::watch_shape(const Ref<Resource> &p_shape) {
	if (p_shape.is_null()) {
		return;
	}
	Callable cb = callable_mp(this, &MujocoServer::_on_static_shape_changed);
	if (!p_shape->is_connected("changed", cb)) {
		p_shape->connect("changed", cb);
	}
}

MujocoWorldState *MujocoServer::get_world(uint64_t p_world, bool p_create) {
	MujocoWorldState **w = worlds.getptr(p_world);
	if (w) {
		return *w;
	}
	if (!p_create) {
		return nullptr;
	}
	MujocoWorldState *state = new MujocoWorldState();
	state->world_id = p_world;
	worlds[p_world] = state;
	return state;
}

void MujocoServer::release_world_if_empty(uint64_t p_world) {
	MujocoWorldState **w = worlds.getptr(p_world);
	if (w && (*w)->is_empty()) {
		(*w)->free_server_objects();
		// Defer, so a world isn't freed while it's being stepped.
		callable_mp(this, &MujocoServer::_on_process_frame).call_deferred();
	}
}

void MujocoServer::_on_physics_frame() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return; // the editor never steps (SPEC §9.3)
	}
	double delta = Engine::get_singleton()->get_time_scale() / (double)Engine::get_singleton()->get_physics_ticks_per_second();
	Vector<MujocoWorldState *> list;
	for (KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		list.push_back(kv.value);
	}
	for (MujocoWorldState *w : list) {
		w->physics_tick(delta);
	}
}

void MujocoServer::_on_process_frame() {
	Vector<uint64_t> empty;
	for (KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		if (kv.value->is_empty()) {
			empty.push_back(kv.key);
		}
	}
	for (uint64_t id : empty) {
		delete worlds[id];
		worlds.erase(id);
	}
	bool editor = Engine::get_singleton()->is_editor_hint();
	for (KeyValue<uint64_t, MujocoWorldState *> &kv : worlds) {
		if (editor) {
			kv.value->editor_process();
		} else if (kv.value->dirty) {
			kv.value->ensure_compiled(); // so the first rendered frame already shows the models
		}
	}
}

} // namespace godot_mujoco
