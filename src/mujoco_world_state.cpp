#include "mujoco_world_state.h"

#include "mujoco_model_3d.h"
#include "mujoco_world.h"

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/time.hpp>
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
	add_setting(S_IMPORT_XML, false, Variant::BOOL);
	add_setting(S_PACKAGE_ROOTS, PackedStringArray(), Variant::PACKED_STRING_ARRAY);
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
	double g = ps->get_setting("physics/3d/default_gravity", 9.8);
	Vector3 gv = ps->get_setting("physics/3d/default_gravity_vector", Vector3(0, -1, 0));
	s.gravity = gv * g;
	if (s.timestep <= 0.0) {
		UtilityFunctions::push_warning("physics/mujoco/timestep must be positive; using 0.002.");
		s.timestep = 0.002;
	}
	return s;
}

// ---------------------------------------------------------------------------------------------
// World

MujocoWorldState::MujocoWorldState() {
	mj_defaultVFS(&vfs);
	vfs_ready = true;
}

MujocoWorldState::~MujocoWorldState() {
	_free_compiled();
	if (vfs_ready) {
		mj_deleteVFS(&vfs);
	}
}

void MujocoWorldState::_free_compiled() {
	if (d) {
		mj_deleteData(d);
		d = nullptr;
	}
	if (m) {
		mj_deleteModel(m);
		m = nullptr;
	}
	if (root) {
		mj_deleteSpec(root);
		root = nullptr;
	}
	for (mjSpec *c : child_copies) {
		mj_deleteSpec(c);
	}
	child_copies.clear();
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
	mark_dirty("instance removed: " + String(p_node->get_name()));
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
		if (Engine::get_singleton()->is_editor_hint()) {
			dirty_since_usec = Time::get_singleton()->get_ticks_usec(); // debounce while dragging
		}
	}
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

bool MujocoWorldState::ensure_compiled() {
	if (dirty) {
		_compile();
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

void MujocoWorldState::_compile() {
	uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	bool editor = Engine::get_singleton()->is_editor_hint();
	String reason = dirty_reason;
	dirty = false;
	dirty_reason = String();

	// Keep the state of instances that survive the recompile (SPEC §6.5).
	struct Saved {
		MujocoModel3D *node;
		uint64_t revision;
		const mjModel *ref;
		std::vector<mjtNum> qpos, qvel, ctrl;
	};
	std::vector<Saved> saved;
	double old_time = d ? d->time : 0.0;
	if (m && d && !editor) {
		for (InstanceBinding &b : bindings) {
			if (!b.node || !b.model.is_valid()) {
				continue;
			}
			Saved s{ b.node, b.model->get_revision(), b.ref, {}, {}, {} };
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

	_free_compiled();
	bindings.clear();
	body_owner.clear();
	settings = WorldSettings::from_project_settings();

	std::vector<MujocoModel3D *> order(instances.ptr(), instances.ptr() + instances.size());
	std::sort(order.begin(), order.end(), [](MujocoModel3D *a, MujocoModel3D *b) { return b->is_greater_than(a); });

	root = mj_makeSpec();
	mjs_setString(root->modelname, "godot_mujoco_world");
	root->option.timestep = settings.timestep;
	root->option.integrator = settings.integrator;
	root->option.solver = settings.solver;
	root->option.iterations = settings.iterations;
	root->option.tolerance = settings.tolerance;
	root->option.cone = settings.cone;
	root->option.impratio = settings.impratio;
	vec_to_mj(settings.gravity, root->option.gravity);
	root->strippath = 0;
	mjsBody *root_world = mjs_findBody(root, "world");

	String errors;
	HashMap<String, bool> used_prefixes;
	mjtSize memory = 0;
	bool memory_set = false;
	std::vector<MujocoModel3D *> failed;

	for (MujocoModel3D *node : order) {
		Ref<MujocoModel> model = node->get_model();
		if (model.is_null()) {
			continue;
		}
		const mjModel *ref = model->get_reference_model();
		if (!ref) {
			errors += vformat("Instance '%s': %s\n", node->get_name(), model->get_reference_error());
			failed.push_back(node);
			continue;
		}
		mjSpec *copy = mj_copySpec(model->get_named_spec());
		if (!copy) {
			errors += vformat("Instance '%s': could not copy the model spec.\n", node->get_name());
			failed.push_back(node);
			continue;
		}
		child_copies.push_back(copy);
		if (copy->memory > 0) {
			memory += copy->memory;
			memory_set = true;
		}

		// Keyframes belong to instances and are applied after compiling (SPEC §6.2).
		std::vector<mjsElement *> keys;
		for (mjsElement *e = mjs_firstElement(copy, mjOBJ_KEY); e; e = mjs_nextElement(copy, e)) {
			keys.push_back(e);
		}
		for (mjsElement *e : keys) {
			mjs_delete(copy, e);
		}

		String vfs_prefix = model->get_vfs_prefix();
		prefix_asset_files(copy, std::string(vfs_prefix.utf8().get_data()));
		mjs_setString(copy->compiler.meshdir, "");
		mjs_setString(copy->compiler.texturedir, "");
		copy->strippath = 0;
		if (!_add_model_files(model)) {
			errors += vformat("Instance '%s': could not load the model's files.\n", node->get_name());
			failed.push_back(node);
			continue;
		}

		// Attaching a world body would turn it into a body (free joints would no longer be top
		// level), so the world body's contents are wrapped in a frame and the frame is attached.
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

		String prefix = instance_path(node) + "/";
		if (used_prefixes.has(prefix)) {
			int k = 2;
			while (used_prefixes.has(vformat("%s#%d/", prefix.trim_suffix("/"), k))) {
				k++;
			}
			prefix = vformat("%s#%d/", prefix.trim_suffix("/"), k);
		}
		used_prefixes[prefix] = true;

		mjsElement *att = mjs_attach(root_world->element, wrap->element, prefix.utf8().get_data(), "");
		if (!att) {
			errors += vformat("Instance '%s': attach failed: %s\n", node->get_name(), String::utf8(mjs_getError(root)));
			failed.push_back(node);
			continue;
		}
		InstanceBinding b;
		b.node = node;
		b.model = model;
		b.ref = ref;
		b.prefix = prefix;
		b.frame = Frame::from_transform(node->get_global_transform()).mul(up_axis_frame(node->get_up_axis()));
		mjsFrame *af = mjs_asFrame(att);
		for (int i = 0; i < 3; i++) {
			af->pos[i] = b.frame.pos[i];
		}
		for (int i = 0; i < 4; i++) {
			af->quat[i] = b.frame.quat[i];
		}
		bindings.push_back(b);

		// A model <option> that differs from the world settings is ignored (SPEC §5.5).
		String warn_key = vformat("%d:%d", (int64_t)model->get_instance_id(), (int64_t)model->get_revision());
		if (!warned_options.has(warn_key)) {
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

	if (settings.arena_size > 0) {
		root->memory = settings.arena_size;
	} else if (memory_set) {
		root->memory = memory;
	}

	if (!bindings.empty()) {
		m = mj_compile(root, &vfs);
		if (!m) {
			errors += String("MuJoCo compile error: ") + String::utf8(mjs_getError(root)) + "\n";
		}
	}

	if (!m) {
		for (InstanceBinding &b : bindings) {
			failed.push_back(b.node);
		}
		bindings.clear();
		for (MujocoModel3D *node : order) {
			node->_mj_compiled(nullptr);
		}
		last_error = errors.strip_edges();
		last_compile_msec = (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0;
		if (!last_error.is_empty()) {
			UtilityFunctions::push_error("MuJoCo world: ", last_error);
		}
		_emit_compiled(last_error.is_empty(), last_error);
		return;
	}

	d = mj_makeData(m);
	body_owner.assign(m->nbody, -1);

	for (size_t bi = 0; bi < bindings.size(); bi++) {
		InstanceBinding &b = bindings[bi];
		const mjModel *ref = b.ref;
		auto map_ids = [&](mjtObj type, int64_t count, std::vector<int> &out) {
			out.assign(count, -1);
			for (int64_t i = 0; i < count; i++) {
				const char *n = mj_id2name(ref, type, (int)i);
				if (type == mjOBJ_BODY && i == 0) {
					out[i] = 0;
					continue;
				}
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
			if (s.node == b.node && s.revision == b.model->get_revision() && s.ref == b.ref &&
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
				restored = true;
				break;
			}
		}
		if (!restored) {
			apply_initial_state(b, b.node->get_keyframe(), true);
		}
	}
	d->time = old_time;
	mj_forward(m, d);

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
		if (InstanceBinding *b = binding_for(node)) {
			node->_mj_compiled(b);
		}
	}
	write_back();
	_emit_compiled(true, last_error);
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
		bool free_root = type == mjJNT_FREE && ref->body_parentid[ref->jnt_bodyid[j]] == 0;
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
	}
}

void MujocoWorldState::teleport_instance(InstanceBinding &b, const Transform3D &p_transform) {
	ERR_FAIL_COND(!m || !d);
	Frame target = Frame::from_transform(p_transform).mul(up_axis_frame(b.node->get_up_axis()));
	// delta = target * frame^-1
	Frame inv;
	mju_negQuat(inv.quat, b.frame.quat);
	mjtNum p[3];
	mju_rotVecQuat(p, b.frame.pos, inv.quat);
	for (int i = 0; i < 3; i++) {
		inv.pos[i] = -p[i];
	}
	Frame delta = target.mul(inv);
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
	b.frame = target;
	b.pending_move = true; // welded roots follow (applied below)
	_apply_moves(false);
	forward();
}

void MujocoWorldState::_apply_moves(bool p_editor) {
	if (!m || !d) {
		return;
	}
	bool any = false;
	for (InstanceBinding &b : bindings) {
		if (!b.pending_move || !b.node) {
			continue;
		}
		b.pending_move = false;
		any = true;
		b.frame = Frame::from_transform(b.node->get_global_transform()).mul(up_axis_frame(b.node->get_up_axis()));
		for (const InstanceBinding::Local &l : b.welded_roots) {
			b.frame.apply_point(l.pos, m->body_pos + 3 * l.world_id);
			mju_mulQuat(m->body_quat + 4 * l.world_id, b.frame.quat, l.quat);
		}
		for (const InstanceBinding::Local &l : b.world_geoms) {
			b.frame.apply_point(l.pos, m->geom_pos + 3 * l.world_id);
			mju_mulQuat(m->geom_quat + 4 * l.world_id, b.frame.quat, l.quat);
		}
		for (const InstanceBinding::Local &l : b.world_sites) {
			b.frame.apply_point(l.pos, m->site_pos + 3 * l.world_id);
			mju_mulQuat(m->site_quat + 4 * l.world_id, b.frame.quat, l.quat);
		}
		if (p_editor) {
			// The editor never steps: free-floating roots follow the node too (SPEC §9.3).
			apply_initial_state(b, b.node->get_keyframe(), true);
		}
	}
	if (any && p_editor) {
		mj_forward(m, d);
	}
}

void MujocoWorldState::forward() {
	if (m && d) {
		mj_forward(m, d);
	}
}

void MujocoWorldState::physics_tick(double p_delta) {
	if (settings.step_mode != 0 && m) {
		return; // MANUAL mode arrives in M2
	}
	if (!ensure_compiled()) {
		return;
	}
	_apply_moves(false);
	ticks++;

	// Substep accumulator (SPEC §7.1 point 4), in units of timesteps. The remainder is carried
	// exactly; the epsilon only absorbs rounding of p_delta / timestep (e.g. 7.9999999999).
	accumulator += p_delta / settings.timestep;
	double whole = std::floor(accumulator + 1e-9);
	accumulator -= whole;
	int n = (int)whole;
	if (n == 0 && !warned_short_tick && p_delta > 0.0) {
		warned_short_tick = true;
		UtilityFunctions::push_warning(vformat("MuJoCo: a physics tick (%.5f s) is shorter than the timestep (%.5f s); some ticks run no substep.",
				p_delta, settings.timestep));
	}
	uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	for (int i = 0; i < n; i++) {
		mj_step(m, d);
	}
	// After mj_step, positions and sensors describe the start of the last substep. Recompute
	// them for the integrated state so write-back, handles and sensors agree with qpos (SPEC
	// §7.1 point 5). mj_forward doesn't change the state or the warm start, so the trajectory
	// is unaffected.
	if (n > 0) {
		mj_forward(m, d);
	}
	// Applied forces act for one tick, like RigidBody3D.apply_force (SPEC §5.4).
	mju_zero(d->xfrc_applied, 6 * m->nbody);
	last_step_usec = (double)(Time::get_singleton()->get_ticks_usec() - t0);
	last_substeps = n;
	substeps_total += n;

	write_back();
	if (world_node) {
		world_node->emit_signal("stepped", d->time);
	}
}

void MujocoWorldState::editor_process() {
	if (dirty) {
		uint64_t now = Time::get_singleton()->get_ticks_usec();
		if (now - dirty_since_usec < 250000) {
			return; // debounce (SPEC section 9.3)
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
}

Error MujocoWorldState::save_mjcf(const String &p_path) {
	ERR_FAIL_COND_V_MSG(!ensure_compiled() || !root, ERR_UNCONFIGURED, "MuJoCo world has no compiled model.");
	String abs = ProjectSettings::get_singleton()->globalize_path(p_path);
	String dir = abs.get_base_dir();
	DirAccess::make_dir_recursive_absolute(dir);
	char err[1024] = "";
	if (mj_saveXML(root, abs.utf8().get_data(), err, sizeof(err)) != 0) {
		ERR_FAIL_V_MSG(ERR_FILE_CANT_WRITE, "save_mjcf: " + String::utf8(err));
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

Dictionary MujocoWorldState::get_stats() const {
	Dictionary s;
	s["sim_time"] = d ? d->time : 0.0;
	s["ticks"] = ticks;
	s["substeps"] = last_substeps;
	s["substeps_total"] = substeps_total;
	s["step_time_usec"] = last_step_usec;
	s["compile_time_msec"] = last_compile_msec;
	s["recompiles"] = recompiles;
	s["contacts"] = d ? (int64_t)d->ncon : 0;
	s["solver_iterations"] = d ? d->solver_niter[0] : 0;
	s["adopted_bodies"] = 0;
	s["accumulator"] = accumulator;
	s["timestep"] = settings.timestep;
	s["instances"] = (int64_t)bindings.size();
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
		// Defer, so a world isn't freed while it's being stepped.
		callable_mp(this, &MujocoServer::_on_process_frame).call_deferred();
	}
}

void MujocoServer::_on_physics_frame() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return; // the editor never steps (SPEC section 9.3)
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
