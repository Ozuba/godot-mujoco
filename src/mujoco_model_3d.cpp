#include "mujoco_model_3d.h"

#include "mj_util.h"
#include "mujoco_attachment_3d.h"
#include "mujoco_handles.h"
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
	_on_model_changed();
}

void MujocoModel3D::set_initial_joint_positions(const Dictionary &p_positions) {
	initial_joint_positions = p_positions;
	_on_model_changed();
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
	world_state->ensure_compiled();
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
static Ref<T> make_handle(MujocoModel3D *p_inst, const String &p_name, mjtObj p_type) {
	Ref<T> h;
	h.instantiate();
	h->_setup(p_inst, p_name, p_type);
	return h;
}

Ref<MujocoBody> MujocoModel3D::body(const String &p_name) { return make_handle<MujocoBody>(this, p_name, mjOBJ_BODY); }
Ref<MujocoJoint> MujocoModel3D::joint(const String &p_name) { return make_handle<MujocoJoint>(this, p_name, mjOBJ_JOINT); }
Ref<MujocoActuator> MujocoModel3D::actuator(const String &p_name) { return make_handle<MujocoActuator>(this, p_name, mjOBJ_ACTUATOR); }
Ref<MujocoSite> MujocoModel3D::site(const String &p_name) { return make_handle<MujocoSite>(this, p_name, mjOBJ_SITE); }
Ref<MujocoSensor> MujocoModel3D::sensor(const String &p_name) { return make_handle<MujocoSensor>(this, p_name, mjOBJ_SENSOR); }
Ref<MujocoGeom> MujocoModel3D::geom(const String &p_name) { return make_handle<MujocoGeom>(this, p_name, mjOBJ_GEOM); }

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
	return gather(world_state->d->qpos, b->qpos);
}

void MujocoModel3D::set_qpos(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_qpos") && scatter(world_state->d->qpos, b->qpos, p_values, "set_qpos")) {
		world_state->forward();
	}
}

PackedFloat64Array MujocoModel3D::get_qvel() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->d->qvel, b->dof);
}

void MujocoModel3D::set_qvel(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_qvel") && scatter(world_state->d->qvel, b->dof, p_values, "set_qvel")) {
		world_state->forward();
	}
}

PackedFloat64Array MujocoModel3D::get_ctrl() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->d->ctrl, b->actuator);
}

void MujocoModel3D::set_ctrl(const PackedFloat64Array &p_values) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (_check_runtime_write("set_ctrl")) {
		scatter(world_state->d->ctrl, b->actuator, p_values, "set_ctrl");
	}
}

PackedFloat64Array MujocoModel3D::get_sensordata() {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL_V(b, PackedFloat64Array());
	return gather(world_state->d->sensordata, b->sensordata);
}

void MujocoModel3D::reset(const String &p_keyframe) {
	InstanceBinding *b = get_binding();
	ERR_FAIL_NULL(b);
	if (!_check_runtime_write("reset")) {
		return;
	}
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
		it.local = local;
		visual_items.push_back(it);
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
	_build_visuals(*b);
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
	for (MujocoAttachment3D *a : attachments) {
		a->_mj_write_back(b);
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
	ClassDB::bind_method(D_METHOD("set_visuals", "visuals"), &MujocoModel3D::set_visuals);
	ClassDB::bind_method(D_METHOD("get_visuals"), &MujocoModel3D::get_visuals);
	ClassDB::bind_method(D_METHOD("set_visual_groups", "groups"), &MujocoModel3D::set_visual_groups);
	ClassDB::bind_method(D_METHOD("get_visual_groups"), &MujocoModel3D::get_visual_groups);

	ClassDB::bind_method(D_METHOD("body", "name"), &MujocoModel3D::body);
	ClassDB::bind_method(D_METHOD("joint", "name"), &MujocoModel3D::joint);
	ClassDB::bind_method(D_METHOD("actuator", "name"), &MujocoModel3D::actuator);
	ClassDB::bind_method(D_METHOD("site", "name"), &MujocoModel3D::site);
	ClassDB::bind_method(D_METHOD("sensor", "name"), &MujocoModel3D::sensor);
	ClassDB::bind_method(D_METHOD("geom", "name"), &MujocoModel3D::geom);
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
	ADD_PROPERTY(PropertyInfo(Variant::INT, "visuals", PROPERTY_HINT_ENUM, "Nodes,Server,None"), "set_visuals", "get_visuals");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "visual_groups", PROPERTY_HINT_FLAGS, "Group 0,Group 1,Group 2,Group 3,Group 4,Group 5"), "set_visual_groups", "get_visual_groups");

	BIND_ENUM_CONSTANT(UP_AXIS_Z);
	BIND_ENUM_CONSTANT(UP_AXIS_Y);
	BIND_ENUM_CONSTANT(VISUALS_NODES);
	BIND_ENUM_CONSTANT(VISUALS_SERVER);
	BIND_ENUM_CONSTANT(VISUALS_NONE);
}

} // namespace godot_mujoco
