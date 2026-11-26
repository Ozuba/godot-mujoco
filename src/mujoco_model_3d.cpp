#include "mujoco_model_3d.h"

#include "mj_util.h"
#include "mujoco_attachment_3d.h"
#include "mujoco_handles.h"
#include "mujoco_overrides.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot_mujoco {

MujocoModel3D::MujocoModel3D() {
	set_notify_transform(true);
}

MujocoModel3D::~MujocoModel3D() {}

void MujocoModel3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_WORLD: {
			Ref<World3D> w = get_world_3d();
			ERR_FAIL_COND(w.is_null());
			MujocoServer *server = MujocoServer::get_singleton();
			server->connect_tree(get_tree());
			world_state = server->get_world((uint64_t)w->get_instance_id(), true);
			world_state->add_instance(this);
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			if (world_state) {
				uint64_t wid = world_state->world_id;
				world_state->remove_instance(this);
				compile_problems.clear(); // from a world it's no longer in
				world_state = nullptr;
				MujocoServer::get_singleton()->release_world_if_empty(wid);
			}
			_clear_visuals();
		} break;
		case NOTIFICATION_TRANSFORM_CHANGED: {
			if (world_state && !_writing_transform) {
				world_state->instance_moved(this);
			}
		} break;
	}
}

void MujocoModel3D::_on_model_changed() {
	if (world_state) {
		world_state->mark_dirty("model changed: " + String(get_name()));
	}
	notify_property_list_changed(); // override properties follow the model's elements
	for (MujocoAttachment3D *a : attachments) {
		a->notify_property_list_changed(); // their body and site lists
	}
	update_configuration_warnings(); // the model may compile now, or not
}

void MujocoModel3D::_validate_property(PropertyInfo &p_property) const {
	if (p_property.name == StringName("keyframe") && model.is_valid()) {
		p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
		p_property.hint_string = String(",").join(model->get_keyframe_names());
	}
}

void MujocoModel3D::set_model(const Ref<MujocoModel> &p_model) {
	if (model == p_model) {
		return;
	}
	Callable cb = callable_mp(this, &MujocoModel3D::_on_model_changed);
	if (model.is_valid() && model->is_connected("changed", cb)) {
		model->disconnect("changed", cb);
	}
	model = p_model;
	handle_cache.clear();
	if (model.is_valid()) {
		model->connect("changed", cb);
		// The import option default_up_axis sets the initial up_axis of new instances (SPEC §5.1).
		if (Engine::get_singleton()->is_editor_hint() && is_inside_tree()) {
			up_axis = model->get_default_up_axis();
			notify_property_list_changed();
		}
	}
	_on_model_changed();
	update_configuration_warnings();
}

void MujocoModel3D::set_up_axis(int p_axis) {
	up_axis = p_axis;
	_on_model_changed();
}

void MujocoModel3D::set_keyframe(const String &p_keyframe) {
	keyframe = p_keyframe;
	if (world_state) {
		world_state->initial_state_changed(this);
	}
}

void MujocoModel3D::set_initial_joint_positions(const Dictionary &p_positions) {
	initial_joint_positions = p_positions;
	if (world_state) {
		world_state->initial_state_changed(this);
	}
}

void MujocoModel3D::set_initial_controls(const Dictionary &p_controls) {
	initial_controls = p_controls;
	if (world_state) {
		world_state->initial_state_changed(this);
	}
}

void MujocoModel3D::set_interaction_radius(double p_radius) {
	double r = MAX(0.0, p_radius);
	bool changes_spares = (interaction_radius > 0) != (r > 0);
	interaction_radius = r;
	if (changes_spares && world_state) {
		world_state->mark_dirty("interaction_radius of " + String(get_name())); // adoption spares
	}
}

void MujocoModel3D::set_visuals(int p_visuals) {
	visuals = p_visuals;
	_on_model_changed();
}

void MujocoModel3D::set_visual_groups(int p_groups) {
	visual_groups = p_groups;
	_on_model_changed();
}

InstanceBinding *MujocoModel3D::get_binding() {
	if (!world_state) {
		return nullptr;
	}
	// A compiled instance uses the current model, even while changes compile in the background
	// (SPEC §6.5). A new instance needs its elements now: compile synchronously.
	if (InstanceBinding *b = world_state->binding_for(this)) {
		return b;
	}
	world_state->ensure_compiled(true);
	return world_state->binding_for(this);
}

bool MujocoModel3D::_check_runtime_write(const char *p_what) const {
	if (Engine::get_singleton()->is_editor_hint()) {
		ERR_PRINT(vformat("MujocoModel3D.%s: writes only happen at runtime, not in the editor (SPEC section 9.3).", p_what));
		return false;
	}
	return true;
}

// ---------------------------------------------------------------------------------------------
// Handles and bulk access

template <typename T>
Ref<T> MujocoModel3D::_handle(const String &p_name, int p_type) {
	String key = itos(p_type) + ":" + p_name;
	if (Ref<RefCounted> *h = handle_cache.getptr(key)) {
		return Ref<T>(Object::cast_to<T>(h->ptr()));
	}
	Ref<T> h;
	h.instantiate();
	h->_setup(this, p_name, (mjtObj)p_type);
	handle_cache[key] = h;
	return h;
}

Ref<MujocoBody> MujocoModel3D::body(const String &p_name) { return _handle<MujocoBody>(p_name, mjOBJ_BODY); }
Ref<MujocoJoint> MujocoModel3D::joint(const String &p_name) { return _handle<MujocoJoint>(p_name, mjOBJ_JOINT); }
Ref<MujocoActuator> MujocoModel3D::actuator(const String &p_name) { return _handle<MujocoActuator>(p_name, mjOBJ_ACTUATOR); }
Ref<MujocoSite> MujocoModel3D::site(const String &p_name) { return _handle<MujocoSite>(p_name, mjOBJ_SITE); }
Ref<MujocoSensor> MujocoModel3D::sensor(const String &p_name) { return _handle<MujocoSensor>(p_name, mjOBJ_SENSOR); }
Ref<MujocoGeom> MujocoModel3D::geom(const String &p_name) { return _handle<MujocoGeom>(p_name, mjOBJ_GEOM); }
Ref<MujocoEquality> MujocoModel3D::equality(const String &p_name) { return _handle<MujocoEquality>(p_name, mjOBJ_EQUALITY); }
Ref<MujocoTendon> MujocoModel3D::tendon(const String &p_name) { return _handle<MujocoTendon>(p_name, mjOBJ_TENDON); }

// ---------------------------------------------------------------------------------------------
// Overrides (SPEC §5.2, §6.5)

void MujocoModel3D::set_overrides(const Dictionary &p_overrides) {
	overrides = p_overrides.duplicate();
	if (world_state) {
		world_state->mark_dirty("overrides of " + String(get_name()));
	}
}

bool MujocoModel3D::_override_default(const String &p_key, Variant &r_value) const {
	OverrideKey k;
	if (model.is_null() || !parse_override_key(p_key, k)) {
		return false;
	}
	const RuntimeAttr *a = find_runtime_attr(k.type, k.attr);
	const mjModel *ref = model->get_reference_model();
	if (!a || !ref) {
		return false;
	}
	int id = mj_name2id(ref, k.type, k.name.utf8().get_data());
	if (id < 0) {
		return false;
	}
	r_value = a->get(ref, id);
	return true;
}

// Pose and control properties (SPEC §5.2): "pose/<joint>" and "control/<actuator>". In the
// editor they are the initial state (initial_joint_positions, initial_controls); at runtime the
// live joint position and control.

bool MujocoModel3D::_pose_control_key(const String &p_key, bool &r_pose, String &r_name) const {
	if (p_key.begins_with("pose/")) {
		r_pose = true;
	} else if (p_key.begins_with("control/")) {
		r_pose = false;
	} else {
		return false;
	}
	r_name = p_key.substr(r_pose ? 5 : 8);
	return !r_name.is_empty();
}

bool MujocoModel3D::_initial_default(bool p_pose, const String &p_name, Variant &r_value) const {
	const mjModel *ref = model.is_valid() ? model->get_reference_model() : nullptr;
	if (!ref) {
		return false;
	}
	int key = keyframe.is_empty() ? -1 : mj_name2id(ref, mjOBJ_KEY, keyframe.utf8().get_data());
	if (p_pose) {
		int j = mj_name2id(ref, mjOBJ_JOINT, p_name.utf8().get_data());
		if (j < 0 || (ref->jnt_type[j] != mjJNT_HINGE && ref->jnt_type[j] != mjJNT_SLIDE)) {
			return false;
		}
		int a = ref->jnt_qposadr[j];
		r_value = key >= 0 ? ref->key_qpos[(int64_t)key * ref->nq + a] : ref->qpos0[a];
	} else {
		int u = mj_name2id(ref, mjOBJ_ACTUATOR, p_name.utf8().get_data());
		if (u < 0) {
			return false;
		}
		r_value = key >= 0 ? ref->key_ctrl[(int64_t)key * ref->nu + u] : 0.0;
	}
	return true;
}

bool MujocoModel3D::_get(const StringName &p_name, Variant &r_ret) const {
	String key = p_name;
	bool pose;
	String name;
	if (_pose_control_key(key, pose, name)) {
		// Live value when compiled (in the editor, the world holds the initial state).
		InstanceBinding *b = world_state ? world_state->binding_for(this) : nullptr;
		if (b && world_state->d) {
			int id = mj_name2id(b->ref, pose ? mjOBJ_JOINT : mjOBJ_ACTUATOR, name.utf8().get_data());
			if (id >= 0) {
				if (pose && (b->ref->jnt_type[id] == mjJNT_HINGE || b->ref->jnt_type[id] == mjJNT_SLIDE) && b->joint[id] >= 0) {
					r_ret = world_state->d->qpos[world_state->m->jnt_qposadr[b->joint[id]]];
					return true;
				}
				if (!pose && b->actuator[id] >= 0) {
					r_ret = world_state->d->ctrl[b->actuator[id]];
					return true;
				}
			}
		}
		const Dictionary &dict = pose ? initial_joint_positions : initial_controls;
		if (dict.has(name)) {
			r_ret = dict[name];
			return true;
		}
		return _initial_default(pose, name, r_ret);
	}
	if (key.count("/") < 2) {
		return false;
	}
	if (overrides.has(key)) {
		r_ret = overrides[key];
		return true;
	}
	return _override_default(key, r_ret);
}

bool MujocoModel3D::_set(const StringName &p_name, const Variant &p_value) {
	String key = p_name;
	bool pose;
	String name;
	if (_pose_control_key(key, pose, name)) {
		if (Engine::get_singleton()->is_editor_hint() || !world_state || !world_state->binding_for(this)) {
			// Initial state (stored), applied without recompiling.
			Dictionary &dict = pose ? initial_joint_positions : initial_controls;
			dict[name] = p_value;
			if (world_state) {
				world_state->initial_state_changed(this);
			}
		} else if (pose) {
			joint(name)->set_position(p_value);
		} else {
			actuator(name)->set_control(p_value);
		}
		return true;
	}
	OverrideKey k;
	if (key.count("/") < 2 || !parse_override_key(key, k)) {
		return false;
	}
	overrides[key] = p_value;
	if (world_state) {
		world_state->override_changed(this, key);
	}
	return true;
}

void MujocoModel3D::_get_property_list(List<PropertyInfo> *p_list) const {
	if (model.is_null()) {
		return;
	}
	const mjModel *ref = model->get_reference_model();
	if (!ref) {
		return;
	}
	auto user_name = [](const char *n) { return n && !(n[0] == '_' && n[1] == '_'); };
	// pose/<joint>: hinge and slide joints, as sliders within their limits.
	for (int64_t j = 0; j < ref->njnt; j++) {
		const char *n = mj_id2name(ref, mjOBJ_JOINT, (int)j);
		int type = ref->jnt_type[j];
		if (!user_name(n) || (type != mjJNT_HINGE && type != mjJNT_SLIDE)) {
			continue;
		}
		// With radians_as_degrees the editor's slider works in degrees, range included: hinge limits are
		// given in degrees (the value itself stays in radians).
		String hint;
		if (type == mjJNT_HINGE) {
			if (ref->jnt_limited[j]) {
				hint = vformat("%s,%s,0.01,radians_as_degrees", Math::rad_to_deg(ref->jnt_range[2 * j]), Math::rad_to_deg(ref->jnt_range[2 * j + 1]));
			} else {
				hint = "-180,180,0.01,or_less,or_greater,radians_as_degrees";
			}
		} else {
			hint = ref->jnt_limited[j] ? vformat("%s,%s,0.0001,suffix:m", ref->jnt_range[2 * j], ref->jnt_range[2 * j + 1]) : String("-1,1,0.0001,or_less,or_greater,suffix:m");
		}
		p_list->push_back(PropertyInfo(Variant::FLOAT, "pose/" + String::utf8(n), PROPERTY_HINT_RANGE, hint, PROPERTY_USAGE_EDITOR));
	}
	// control/<actuator>, within the control range when limited.
	for (int64_t u = 0; u < ref->nu; u++) {
		const char *n = mj_id2name(ref, mjOBJ_ACTUATOR, (int)u);
		if (!user_name(n)) {
			continue;
		}
		PropertyHint h = PROPERTY_HINT_NONE;
		String hint;
		if (ref->actuator_ctrllimited[u]) {
			h = PROPERTY_HINT_RANGE;
			hint = vformat("%s,%s,0.0001", ref->actuator_ctrlrange[2 * u], ref->actuator_ctrlrange[2 * u + 1]);
		}
		p_list->push_back(PropertyInfo(Variant::FLOAT, "control/" + String::utf8(n), h, hint, PROPERTY_USAGE_EDITOR));
	}
	// Overrides: every runtime-capable attribute of every named element, in sections by kind and name.
	for (const RuntimeAttr &a : runtime_attrs()) {
		int64_t count = 0;
		switch (a.type) {
			case mjOBJ_BODY:
				count = ref->nbody;
				break;
			case mjOBJ_JOINT:
				count = ref->njnt;
				break;
			case mjOBJ_GEOM:
				count = ref->ngeom;
				break;
			case mjOBJ_SITE:
				count = ref->nsite;
				break;
			case mjOBJ_ACTUATOR:
				count = ref->nu;
				break;
			case mjOBJ_TENDON:
				count = ref->ntendon;
				break;
			default:
				break;
		}
		for (int64_t i = (a.type == mjOBJ_BODY ? 1 : 0); i < count; i++) {
			const char *n = mj_id2name(ref, a.type, (int)i);
			if (!user_name(n)) {
				continue; // unnamed elements have internal names
			}
			p_list->push_back(PropertyInfo(a.value_type, vformat("%s/%s/%s", a.kind, String::utf8(n), a.attr), PROPERTY_HINT_NONE, "", PROPERTY_USAGE_EDITOR));
		}
	}
}

bool MujocoModel3D::_property_can_revert(const StringName &p_name) const {
	bool pose;
	String name;
	if (_pose_control_key(p_name, pose, name)) {
		return (pose ? initial_joint_positions : initial_controls).has(name);
	}
	return overrides.has(String(p_name));
}

bool MujocoModel3D::_property_get_revert(const StringName &p_name, Variant &r_property) const {
	bool pose;
	String name;
	if (_pose_control_key(p_name, pose, name)) {
		return _initial_default(pose, name, r_property);
	}
	return _override_default(p_name, r_property);
}

MujocoModel3D *MujocoModel3D::find_parent_instance() const {
	for (Node *p = get_parent(); p; p = p->get_parent()) {
		if (MujocoModel3D *m = Object::cast_to<MujocoModel3D>(p)) {
			return m;
		}
	}
	return nullptr;
}

MujocoAttachment3D *MujocoModel3D::find_attachment_to(const MujocoModel3D *p_parent) const {
	for (Node *p = get_parent(); p && p != p_parent; p = p->get_parent()) {
		if (MujocoAttachment3D *a = Object::cast_to<MujocoAttachment3D>(p)) {
			return a;
		}
	}
	return nullptr;
}

PackedStringArray MujocoModel3D::_get_configuration_warnings() const {
	PackedStringArray w;
	if (model.is_null()) {
		w.push_back("Set a model (an imported .mjcf, .xml or .urdf file) for this node to simulate.");
	} else if (!model->get_reference_model()) {
		w.push_back("The model doesn't compile: " + model->get_reference_error());
	}
	bool attachment_missing = false;
	if (MujocoModel3D *p = find_parent_instance()) {
		if (!find_attachment_to(p)) {
			attachment_missing = true;
			w.push_back("A MujocoModel3D under another MujocoModel3D needs a MujocoAttachment3D in between (SPEC section 5.2).");
		}
	}
	for (const String &p : compile_problems) {
		if (attachment_missing && p.contains("without a MujocoAttachment3D")) {
			continue; // said above
		}
		w.push_back(p);
	}
	return w;
}

void MujocoModel3D::collect_body_meshes(int p_world_body, Vector<Ref<Mesh>> &r_meshes, Vector<Transform3D> &r_transforms) const {
	const mjModel *m = world_state ? world_state->m : nullptr;
	if (!m) {
		return;
	}
	for (const VisualItem &it : visual_items) {
		int body = it.geom >= 0 && it.geom < m->ngeom ? m->geom_bodyid[it.geom] : it.body;
		MeshInstance3D *mi = Object::cast_to<MeshInstance3D>(it.node);
		if (body == p_world_body && mi && mi->get_mesh().is_valid() && mi->is_inside_tree()) {
			r_meshes.push_back(mi->get_mesh());
			r_transforms.push_back(mi->get_global_transform());
		}
	}
}

void MujocoModel3D::_set_compile_problems(const PackedStringArray &p_problems) {
	if (p_problems == compile_problems) {
		return;
	}
	compile_problems = p_problems;
	update_configuration_warnings();
}

static PackedFloat64Array gather(const mjtNum *src, const std::vector<int> &map) {
	PackedFloat64Array out;
	out.resize(map.size());
	double *w = out.ptrw();
	for (size_t i = 0; i < map.size(); i++) {
		w[i] = map[i] >= 0 ? src[map[i]] : 0.0;
	}
	return out;
}

static bool scatter(mjtNum *dst, const std::vector<int> &map, const PackedFloat64Array &values, const char *what) {
	ERR_FAIL_COND_V_MSG((size_t)values.size() != map.size(), false,
			vformat("MujocoModel3D.%s: expected %d values, got %d.", what, (int64_t)map.size(), values.size()));
	const double *r = values.ptr();
	for (size_t i = 0; i < map.size(); i++) {
		if (map[i] >= 0) {
			dst[map[i]] = r[i];
		}
	}
	return true;
}

PackedFloat64Array MujocoModel3D::get_qpos() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->data_for_caller()->qpos, b->qpos);
}

void MujocoModel3D::set_qpos(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_qpos")) {
		world_state->begin_state_write();
	}
	if (_check_runtime_write("set_qpos") && scatter(world_state->data_for_caller()->qpos, b->qpos, p_values, "set_qpos")) {
		world_state->forward();
	}
}

PackedFloat64Array MujocoModel3D::get_qvel() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->data_for_caller()->qvel, b->dof);
}

void MujocoModel3D::set_qvel(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_qvel")) {
		world_state->begin_state_write();
	}
	if (_check_runtime_write("set_qvel") && scatter(world_state->data_for_caller()->qvel, b->dof, p_values, "set_qvel")) {
		world_state->forward();
	}
}

PackedFloat64Array MujocoModel3D::get_ctrl() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->data_for_caller()->ctrl, b->actuator);
}

void MujocoModel3D::set_ctrl(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_ctrl")) {
		ERR_FAIL_COND_MSG((size_t)p_values.size() != b->actuator.size(), vformat("MujocoModel3D.set_ctrl: expected %d values, got %d.", (int64_t)b->actuator.size(), p_values.size()));
		mjData *dd = world_state->data_for_caller();
		for (size_t i = 0; i < b->actuator.size(); i++) {
			if (b->actuator[i] >= 0) {
				world_state->write_ctrl(dd, b->actuator[i], p_values[i]);
			}
		}
	}
}

PackedFloat64Array MujocoModel3D::get_sensordata() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->data_for_caller()->sensordata, b->sensordata);
}

// ---------------------------------------------------------------------------------------------
// Dynamics (DECISIONS.md D59). Everything is in the instance's dofs (get_qvel's order) and Godot's
// world frame; inside a MujocoController's _substep it reads the state being stepped.

int MujocoModel3D::get_dof_count() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, 0);
	return (int)b->dof.size();
}

// The joint-space inertia matrix, row-major n x n.
PackedFloat64Array MujocoModel3D::get_mass_matrix() {
	PackedFloat64Array out;
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, out);
	const mjModel *m = world_state->m;
	const mjData *dd = world_state->data_for_caller();
	int nv = (int)m->nv, n = (int)b->dof.size();
	std::vector<mjtNum> full((size_t)nv * nv);
	mj_fullM(m, dd, full.data());
	out.resize(n * n);
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			int a = b->dof[i], c = b->dof[j];
			out.set(i * n + j, a >= 0 && c >= 0 ? full[(size_t)a * nv + c] : 0.0);
		}
	}
	return out;
}

// Coriolis, centrifugal and gravity forces (MuJoCo's qfrc_bias): M qacc + bias = applied + passive +
// actuator + constraint forces.
PackedFloat64Array MujocoModel3D::get_bias_forces() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->data_for_caller()->qfrc_bias, b->dof);
}

// The generalized forces that produce the given accelerations of this instance's dofs in the
// current state (MuJoCo's mj_inverse, on scratch data: the simulation isn't touched). Other dofs
// keep their current accelerations. Contacts and constraints are included, as in MuJoCo.
PackedFloat64Array MujocoModel3D::inverse_dynamics(const PackedFloat64Array &p_qacc) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	ERR_FAIL_COND_V_MSG((size_t)p_qacc.size() != b->dof.size(), PackedFloat64Array(), vformat("MujocoModel3D.inverse_dynamics: expected %d values, got %d.", (int64_t)b->dof.size(), p_qacc.size()));
	const mjModel *m = world_state->m;
	mjData *src = world_state->data_for_caller();
	mjData *sd = world_state->scratch_data();
	ERR_FAIL_NULL_V(sd, PackedFloat64Array());
	mj_copyData(sd, m, src);
	for (size_t i = 0; i < b->dof.size(); i++) {
		if (b->dof[i] >= 0) {
			sd->qacc[b->dof[i]] = p_qacc[(int64_t)i];
		}
	}
	mj_inverse(m, sd);
	return gather(sd->qfrc_inverse, b->dof);
}

// Generalized forces on this instance's dofs (MuJoCo's qfrc_applied), for the rest of the tick, like
// apply_force; inside a controller, for the rest of the step.
void MujocoModel3D::set_generalized_forces(const PackedFloat64Array &p_forces) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (!_check_runtime_write("set_generalized_forces")) {
		return;
	}
	ERR_FAIL_COND_MSG((size_t)p_forces.size() != b->dof.size(), vformat("MujocoModel3D.set_generalized_forces: expected %d values, got %d.", (int64_t)b->dof.size(), p_forces.size()));
	mjData *dd = world_state->data_for_caller();
	for (size_t i = 0; i < b->dof.size(); i++) {
		if (b->dof[i] >= 0) {
			world_state->write_qfrc(dd, b->dof[i], p_forces[(int64_t)i]);
		}
	}
}

// The instance's center of mass (its bodies, mass-weighted), in Godot's world frame.
Vector3 MujocoModel3D::get_center_of_mass() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, Vector3());
	const mjModel *m = world_state->m;
	const mjData *dd = world_state->data_for_caller();
	mjtNum sum[3] = { 0, 0, 0 }, mass = 0;
	for (size_t k = 1; k < b->body.size(); k++) {
		int wb = b->body[k];
		if (wb > 0) {
			mju_addToScl3(sum, dd->xipos + 3 * wb, m->body_mass[wb]);
			mass += m->body_mass[wb];
		}
	}
	if (mass <= 0) {
		return Vector3();
	}
	mju_scl3(sum, sum, 1.0 / mass);
	return vec_from_mj(sum);
}

void MujocoModel3D::reset(const String &p_keyframe) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (!_check_runtime_write("reset")) {
		return;
	}
	world_state->begin_state_write();
	world_state->apply_initial_state(*b, p_keyframe.is_empty() ? keyframe : p_keyframe, true);
	for (int w : b->dof) {
		world_state->d->qvel[w] = 0.0;
		world_state->d->qacc_warmstart[w] = 0.0;
	}
	world_state->forward();
	_mj_write_back(*b);
	reset_physics_interpolation();
}

void MujocoModel3D::teleport(const Transform3D &p_transform) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (!_check_runtime_write("teleport")) {
		return;
	}
	world_state->begin_state_write();
	ERR_FAIL_COND_MSG(b->parent >= 0, "MujocoModel3D.teleport: a nested instance moves with its parent; move its attachment instead.");
	_writing_transform = true;
	set_global_transform(p_transform);
	_writing_transform = false;
	world_state->teleport_instance(*b, get_global_transform());
	_mj_write_back(*b);
	reset_physics_interpolation();
}

String MujocoModel3D::get_full_name(const String &p_name) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, String());
	return b->prefix + p_name;
}

// ---------------------------------------------------------------------------------------------
// Compile notifications, visuals and write-back

void MujocoModel3D::_register_attachment(MujocoAttachment3D *p_attachment) {
	if (attachments.find(p_attachment) < 0) {
		attachments.push_back(p_attachment);
	}
	if (world_state) {
		if (InstanceBinding *b = world_state->binding_for(this)) {
			p_attachment->_mj_compiled(b);
			p_attachment->_mj_write_back(*b);
		}
	}
}

void MujocoModel3D::_unregister_attachment(MujocoAttachment3D *p_attachment) {
	attachments.erase(p_attachment);
}

void MujocoModel3D::_clear_visuals() {
	visual_items.clear();
	dynamic_visuals.clear(); // their nodes are children of visual_root
	visuals_ref = nullptr;
	if (visual_root) {
		remove_child(visual_root);
		visual_root->queue_free();
		visual_root = nullptr;
	}
	visual_cache.materials.clear();
	visual_cache.textures.clear();
}

void MujocoModel3D::_build_visuals(const InstanceBinding &b) {
	_clear_visuals();
	if (visuals == VISUALS_NONE) {
		return;
	}
	if (visuals == VISUALS_SERVER && !warned_server_visuals) {
		warned_server_visuals = true;
		UtilityFunctions::push_warning(vformat("MujocoModel3D '%s': visuals = SERVER is not implemented yet; drawing with NODES.", get_name()));
	}
	const mjModel *m = world_state->m;
	// Internal nodes, without an owner, so they're never saved with the scene (SPEC §9.3).
	visual_root = memnew(Node3D);
	visual_root->set_name("_MujocoVisuals");
	add_child(visual_root, false, INTERNAL_MODE_BACK);

	for (size_t rg = 0; rg < b.geom.size(); rg++) {
		int g = b.geom[rg];
		if (g < 0) {
			continue;
		}
		int group = m->geom_group[g];
		if (group < 0 || group > 30 || !(visual_groups & (1 << group))) {
			continue;
		}
		Transform3D extra;
		Ref<Mesh> mesh = visual_mesh_for_geom(m, g, b.prefix, b.model.ptr(), extra);
		if (mesh.is_null()) {
			continue;
		}
		Ref<Material> mat = visual_material_for_geom(m, g, b.prefix, visual_cache);
		const float *rgba = m->geom_rgba + 4 * g;
		int matid = m->geom_matid[g];
		float alpha = (matid >= 0 && rgba[0] == 0.5f && rgba[1] == 0.5f && rgba[2] == 0.5f && rgba[3] == 1.0f) ? m->mat_rgba[4 * matid + 3] : rgba[3];
		if (alpha <= 0.0f) {
			continue;
		}
		MeshInstance3D *mi = memnew(MeshInstance3D);
		mi->set_mesh(mesh);
		mi->set_material_override(mat);
		mi->set_as_top_level(true);
		visual_root->add_child(mi);
		VisualItem it;
		it.node = mi;
		it.geom = g;
		it.ref_geom = (int)rg;
		it.local = extra;
		visual_items.push_back(it);
	}

	// Godot-side visuals recorded by the importers (SPEC §5.1.1, §8).
	Array gv = b.model->get_godot_visuals();
	for (int i = 0; i < gv.size(); i++) {
		Dictionary v = gv[i];
		String body_name = v.get("body", "");
		Ref<PackedScene> scene = v.get("scene", Variant());
		Transform3D local = v.get("transform", Transform3D());
		int group = v.get("group", 1);
		if (scene.is_null() || !(visual_groups & (1 << group))) {
			continue;
		}
		int rb = mj_name2id(b.ref, mjOBJ_BODY, body_name.utf8().get_data());
		if (body_name == "world") {
			rb = 0;
		}
		if (rb < 0 || b.body[rb] < 0) {
			UtilityFunctions::push_warning(vformat("MujocoModel3D '%s': visual for unknown body '%s'.", get_name(), body_name));
			continue;
		}
		Node *inst = scene->instantiate();
		Node3D *n3 = Object::cast_to<Node3D>(inst);
		if (!n3) {
			memdelete(inst);
			continue;
		}
		n3->set_as_top_level(true);
		visual_root->add_child(n3);
		VisualItem it;
		it.node = n3;
		it.body = b.body[rb];
		it.ref_body = rb;
		it.local = local;
		visual_items.push_back(it);
	}
}

void MujocoModel3D::_build_dynamic_visuals(const InstanceBinding &b) {
	for (DynamicVisual &dv : dynamic_visuals) {
		if (dv.node) {
			dv.node->queue_free();
		}
	}
	dynamic_visuals.clear();
	if (!visual_root || !world_state || !world_state->m) {
		return;
	}
	const mjModel *m = world_state->m;
	int me = world_state->binding_index_for(this);
	auto owned = [&](int body) { return body > 0 && body < (int)world_state->body_owner.size() && world_state->body_owner[body] == me; };
	auto visible = [&](int group, int matid, const float *rgba) {
		float alpha = matid >= 0 ? m->mat_rgba[4 * matid + 3] : rgba[3];
		return group >= 0 && group <= 30 && (visual_groups & (1 << group)) && alpha > 0.0f;
	};
	auto add = [&](int kind, int id, int matid, const float *rgba, bool double_sided) {
		DynamicVisual dv;
		dv.kind = kind;
		dv.id = id;
		dv.mesh.instantiate();
		dv.node = memnew(MeshInstance3D);
		dv.node->set_mesh(dv.mesh);
		dv.node->set_material_override(visual_material_for(m, matid, rgba, double_sided, visual_cache));
		dv.node->set_as_top_level(true); // vertices are in world coordinates
		visual_root->add_child(dv.node);
		dv.node->set_global_transform(Transform3D());
		dynamic_visuals.push_back(dv);
	};
	// A flex belongs to the instance owning its vertex bodies (pinned vertices are on the world body).
	for (int f = 0; f < m->nflex; f++) {
		bool mine = false;
		for (int v = m->flex_vertadr[f]; v < m->flex_vertadr[f] + m->flex_vertnum[f] && !mine; v++) {
			mine = owned(m->flex_vertbodyid[v]);
		}
		for (int n = m->flex_nodeadr[f]; n < m->flex_nodeadr[f] + m->flex_nodenum[f] && !mine; n++) {
			mine = owned(m->flex_nodebodyid[n]);
		}
		if (mine && visible(m->flex_group[f], m->flex_matid[f], m->flex_rgba + 4 * f)) {
			add(DYNAMIC_FLEX, f, m->flex_matid[f], m->flex_rgba + 4 * f, m->flex_dim[f] == 2);
		}
	}
	// Spatial tendons (fixed tendons, made of joints, have no path to draw).
	for (int t = 0; t < m->ntendon; t++) {
		int adr = m->tendon_adr[t];
		if (m->tendon_num[t] == 0 || m->wrap_type[adr] == mjWRAP_JOINT) {
			continue;
		}
		bool mine = false;
		for (int w = adr; w < adr + m->tendon_num[t] && !mine; w++) {
			int obj = m->wrap_objid[w];
			if (m->wrap_type[w] == mjWRAP_SITE) {
				mine = owned(m->site_bodyid[obj]);
			} else if (m->wrap_type[w] == mjWRAP_SPHERE || m->wrap_type[w] == mjWRAP_CYLINDER) {
				mine = owned(m->geom_bodyid[obj]);
			}
		}
		if (mine && visible(m->tendon_group[t], m->tendon_matid[t], m->tendon_rgba + 4 * t)) {
			add(DYNAMIC_TENDON, t, m->tendon_matid[t], m->tendon_rgba + 4 * t, false);
		}
	}
	for (int sk = 0; sk < m->nskin; sk++) {
		bool mine = m->skin_bonenum[sk] > 0 && owned(m->skin_bonebodyid[m->skin_boneadr[sk]]);
		if (mine && visible(m->skin_group[sk], m->skin_matid[sk], m->skin_rgba + 4 * sk)) {
			add(DYNAMIC_SKIN, sk, m->skin_matid[sk], m->skin_rgba + 4 * sk, false);
		}
	}
}

void MujocoModel3D::_update_dynamic_visuals() {
	if (dynamic_visuals.is_empty() || !world_state || !world_state->m || !world_state->d) {
		return;
	}
	const mjModel *m = world_state->m;
	const mjData *d = world_state->d;
	PackedVector3Array v, n;
	PackedVector2Array uv;
	for (DynamicVisual &dv : dynamic_visuals) {
		bool ok = false;
		uv.clear();
		switch (dv.kind) {
			case DYNAMIC_FLEX:
				ok = flex_triangles(m, d, dv.id, v, &n);
				break;
			case DYNAMIC_TENDON:
				ok = tendon_triangles(m, d, dv.id, v, n);
				break;
			case DYNAMIC_SKIN:
				ok = skin_triangles(m, d, dv.id, v, n, uv);
				break;
		}
		dv.mesh->clear_surfaces();
		dv.node->set_visible(ok);
		if (!ok) {
			continue;
		}
		Array arrays;
		arrays.resize(Mesh::ARRAY_MAX);
		arrays[Mesh::ARRAY_VERTEX] = v;
		arrays[Mesh::ARRAY_NORMAL] = n;
		if (!uv.is_empty()) {
			arrays[Mesh::ARRAY_TEX_UV] = uv;
		}
		dv.mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	}
}

void MujocoModel3D::_mj_compiled(const InstanceBinding *b) {
	if (!b) {
		_clear_visuals();
		for (MujocoAttachment3D *a : attachments) {
			a->_mj_compiled(nullptr);
		}
		return;
	}
	if (visual_root && visuals_ref == b->ref && visuals_built_mode == visuals && visuals_built_groups == visual_groups) {
		// Same reference model: the visuals are the same; only the world ids changed.
		for (VisualItem &it : visual_items) {
			if (it.ref_geom >= 0) {
				it.geom = b->geom[it.ref_geom];
			} else if (it.ref_body >= 0) {
				it.body = b->body[it.ref_body];
			}
		}
	} else {
		_build_visuals(*b);
		visuals_ref = b->ref;
		visuals_built_mode = visuals;
		visuals_built_groups = visual_groups;
	}
	_build_dynamic_visuals(*b); // world ids of flexes, tendons and skins change with every compile
	for (MujocoAttachment3D *a : attachments) {
		a->_mj_compiled(b);
	}
}

void MujocoModel3D::_mj_write_back(const InstanceBinding &b) {
	const mjData *d = world_state->d;
	for (VisualItem &it : visual_items) {
		Transform3D t;
		if (it.geom >= 0) {
			t = xform_from_mat(d->geom_xpos + 3 * it.geom, d->geom_xmat + 9 * it.geom);
		} else {
			t = xform_from_mat(d->xpos + 3 * it.body, d->xmat + 9 * it.body);
		}
		it.node->set_global_transform(t * it.local);
	}
	_update_dynamic_visuals();
	for (MujocoAttachment3D *a : attachments) {
		a->_mj_write_back(b);
	}
	if (Engine::get_singleton()->is_editor_hint()) {
		update_gizmos(); // joint handles follow a new pose (the editor writes back only on changes)
	}
}

// ---------------------------------------------------------------------------------------------

void MujocoModel3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_model", "model"), &MujocoModel3D::set_model);
	ClassDB::bind_method(D_METHOD("get_model"), &MujocoModel3D::get_model);
	ClassDB::bind_method(D_METHOD("set_up_axis", "axis"), &MujocoModel3D::set_up_axis);
	ClassDB::bind_method(D_METHOD("get_up_axis"), &MujocoModel3D::get_up_axis);
	ClassDB::bind_method(D_METHOD("set_keyframe", "keyframe"), &MujocoModel3D::set_keyframe);
	ClassDB::bind_method(D_METHOD("get_keyframe"), &MujocoModel3D::get_keyframe);
	ClassDB::bind_method(D_METHOD("set_initial_joint_positions", "positions"), &MujocoModel3D::set_initial_joint_positions);
	ClassDB::bind_method(D_METHOD("get_initial_joint_positions"), &MujocoModel3D::get_initial_joint_positions);
	ClassDB::bind_method(D_METHOD("set_initial_controls", "controls"), &MujocoModel3D::set_initial_controls);
	ClassDB::bind_method(D_METHOD("get_initial_controls"), &MujocoModel3D::get_initial_controls);
	ClassDB::bind_method(D_METHOD("set_overrides", "overrides"), &MujocoModel3D::set_overrides);
	ClassDB::bind_method(D_METHOD("get_overrides"), &MujocoModel3D::get_overrides);
	ClassDB::bind_method(D_METHOD("set_visuals", "visuals"), &MujocoModel3D::set_visuals);
	ClassDB::bind_method(D_METHOD("get_visuals"), &MujocoModel3D::get_visuals);
	ClassDB::bind_method(D_METHOD("set_interaction_radius", "radius"), &MujocoModel3D::set_interaction_radius);
	ClassDB::bind_method(D_METHOD("get_interaction_radius"), &MujocoModel3D::get_interaction_radius);
	ClassDB::bind_method(D_METHOD("set_visual_groups", "groups"), &MujocoModel3D::set_visual_groups);
	ClassDB::bind_method(D_METHOD("get_visual_groups"), &MujocoModel3D::get_visual_groups);

	ClassDB::bind_method(D_METHOD("body", "name"), &MujocoModel3D::body);
	ClassDB::bind_method(D_METHOD("joint", "name"), &MujocoModel3D::joint);
	ClassDB::bind_method(D_METHOD("actuator", "name"), &MujocoModel3D::actuator);
	ClassDB::bind_method(D_METHOD("site", "name"), &MujocoModel3D::site);
	ClassDB::bind_method(D_METHOD("tendon", "name"), &MujocoModel3D::tendon);
	ClassDB::bind_method(D_METHOD("sensor", "name"), &MujocoModel3D::sensor);
	ClassDB::bind_method(D_METHOD("geom", "name"), &MujocoModel3D::geom);
	ClassDB::bind_method(D_METHOD("equality", "name"), &MujocoModel3D::equality);
	ClassDB::bind_method(D_METHOD("get_dof_count"), &MujocoModel3D::get_dof_count);
	ClassDB::bind_method(D_METHOD("get_mass_matrix"), &MujocoModel3D::get_mass_matrix);
	ClassDB::bind_method(D_METHOD("get_bias_forces"), &MujocoModel3D::get_bias_forces);
	ClassDB::bind_method(D_METHOD("inverse_dynamics", "qacc"), &MujocoModel3D::inverse_dynamics);
	ClassDB::bind_method(D_METHOD("set_generalized_forces", "forces"), &MujocoModel3D::set_generalized_forces);
	ClassDB::bind_method(D_METHOD("get_center_of_mass"), &MujocoModel3D::get_center_of_mass);
	ClassDB::bind_method(D_METHOD("get_qpos"), &MujocoModel3D::get_qpos);
	ClassDB::bind_method(D_METHOD("set_qpos", "values"), &MujocoModel3D::set_qpos);
	ClassDB::bind_method(D_METHOD("get_qvel"), &MujocoModel3D::get_qvel);
	ClassDB::bind_method(D_METHOD("set_qvel", "values"), &MujocoModel3D::set_qvel);
	ClassDB::bind_method(D_METHOD("get_ctrl"), &MujocoModel3D::get_ctrl);
	ClassDB::bind_method(D_METHOD("set_ctrl", "values"), &MujocoModel3D::set_ctrl);
	ClassDB::bind_method(D_METHOD("get_sensordata"), &MujocoModel3D::get_sensordata);
	ClassDB::bind_method(D_METHOD("reset", "keyframe"), &MujocoModel3D::reset, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("teleport", "transform"), &MujocoModel3D::teleport);
	ClassDB::bind_method(D_METHOD("get_full_name", "name"), &MujocoModel3D::get_full_name);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "model", PROPERTY_HINT_RESOURCE_TYPE, "MujocoModel"), "set_model", "get_model");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "up_axis", PROPERTY_HINT_ENUM, "Z,Y"), "set_up_axis", "get_up_axis");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "keyframe"), "set_keyframe", "get_keyframe");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "initial_joint_positions"), "set_initial_joint_positions", "get_initial_joint_positions");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "initial_controls"), "set_initial_controls", "get_initial_controls");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "overrides"), "set_overrides", "get_overrides");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "visuals", PROPERTY_HINT_ENUM, "Nodes,Server,None"), "set_visuals", "get_visuals");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "interaction_radius", PROPERTY_HINT_RANGE, "0,5,0.01,or_greater,suffix:m"), "set_interaction_radius", "get_interaction_radius");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "visual_groups", PROPERTY_HINT_FLAGS, "Group 0,Group 1,Group 2,Group 3,Group 4,Group 5"), "set_visual_groups", "get_visual_groups");

	BIND_ENUM_CONSTANT(UP_AXIS_Z);
	BIND_ENUM_CONSTANT(UP_AXIS_Y);
	BIND_ENUM_CONSTANT(VISUALS_NODES);
	BIND_ENUM_CONSTANT(VISUALS_SERVER);
	BIND_ENUM_CONSTANT(VISUALS_NONE);
}

} // namespace godot_mujoco
