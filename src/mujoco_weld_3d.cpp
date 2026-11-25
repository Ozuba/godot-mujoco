#include "mujoco_weld_3d.h"

#include "mujoco_attachment_3d.h"
#include "mujoco_model_3d.h"
#include "mujoco_world.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

// A body named by a node: a MujocoAttachment3D following a body, or a MujocoModel3D and a body name
// (empty: the model's first body, its root). An empty path is the world. r_ok is false on errors.
Ref<MujocoBody> MujocoWeld3D::_resolve(const NodePath &p_path, const String &p_body, bool &r_ok) const {
	r_ok = true;
	if (p_path.is_empty()) {
		return Ref<MujocoBody>();
	}
	Node *n = get_node_or_null(p_path);
	if (MujocoAttachment3D *a = Object::cast_to<MujocoAttachment3D>(n)) {
		Ref<MujocoBody> h = a->get_body_handle();
		r_ok = h.is_valid();
		return h;
	}
	if (MujocoModel3D *m = Object::cast_to<MujocoModel3D>(n)) {
		String name = p_body;
		if (name.is_empty() && m->get_model().is_valid()) {
			PackedStringArray names = m->get_model()->get_body_names();
			name = names.is_empty() ? String() : names[0];
		}
		r_ok = !name.is_empty();
		return r_ok ? m->body(name) : Ref<MujocoBody>();
	}
	r_ok = false;
	return Ref<MujocoBody>();
}

void MujocoWeld3D::_create() {
	if (equality.is_valid() || !is_inside_tree() || Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	bool ok_a, ok_b;
	Ref<MujocoBody> a = _resolve(node_a, body_a, ok_a);
	Ref<MujocoBody> b = _resolve(node_b, body_b, ok_b);
	if (!ok_a || !ok_b || (a.is_null() && b.is_null())) {
		return; // reported by the configuration warnings
	}
	MujocoModel3D *inst = a.is_valid() ? a->get_instance() : b->get_instance();
	MujocoWorldState *s = inst ? inst->get_world_state() : nullptr;
	ERR_FAIL_NULL_MSG(s, vformat("MujocoWeld3D '%s': the bodies aren't in a MuJoCo world.", get_name()));
	equality = add_world_equality(s, type == TYPE_WELD ? mjEQ_WELD : mjEQ_CONNECT, a, b);
	world = s->world_id;
	pending = equality.is_valid();
	set_physics_process_internal(pending);
}

void MujocoWeld3D::_destroy() {
	if (equality.is_valid()) {
		MujocoServer *srv = MujocoServer::get_singleton();
		if (MujocoWorldState *s = srv ? srv->get_world(world, false) : nullptr) {
			remove_world_equality(s, equality);
		}
	}
	equality.unref();
	pending = false;
	set_physics_process_internal(false);
}

// Settings changed: rebuild the constraint (once the node is ready; before that, READY creates it).
void MujocoWeld3D::_recreate() {
	_destroy();
	if (is_node_ready()) {
		_create();
	}
	update_configuration_warnings();
}

// Activating holds the bodies at their relative pose of that moment, like a Joint3D binds bodies where
// they are: in the scene's layout at startup.
void MujocoWeld3D::_apply_active() {
	if (equality.is_null() || pending) {
		return;
	}
	if (active) {
		equality->activate(true);
	} else {
		equality->set_active(false);
	}
}

void MujocoWeld3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY: {
			_create();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_destroy();
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			// The constraint exists after the recompile that adds it (the first compile, for welds in the
			// scene at startup).
			if (pending && equality.is_valid() && equality->is_valid()) {
				pending = false;
				set_physics_process_internal(false);
				_apply_active();
			}
		} break;
	}
}

void MujocoWeld3D::_validate_property(PropertyInfo &p_property) const {
	bool is_a = p_property.name == StringName("body_a");
	if (!is_a && p_property.name != StringName("body_b")) {
		return;
	}
	Node *n = is_inside_tree() ? get_node_or_null(is_a ? node_a : node_b) : nullptr;
	MujocoModel3D *m = Object::cast_to<MujocoModel3D>(n);
	if (!m) {
		p_property.usage = PROPERTY_USAGE_NO_EDITOR; // only used with a MujocoModel3D
		return;
	}
	if (m->get_model().is_valid()) {
		p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
		p_property.hint_string = String(",").join(m->get_model()->get_body_names());
	}
}

void MujocoWeld3D::set_node_a(const NodePath &p_path) {
	node_a = p_path;
	notify_property_list_changed();
	_recreate();
}

void MujocoWeld3D::set_node_b(const NodePath &p_path) {
	node_b = p_path;
	notify_property_list_changed();
	_recreate();
}

void MujocoWeld3D::set_body_a(const String &p_body) {
	body_a = p_body;
	_recreate();
}

void MujocoWeld3D::set_body_b(const String &p_body) {
	body_b = p_body;
	_recreate();
}

void MujocoWeld3D::set_type(Type p_type) {
	type = p_type;
	_recreate();
}

void MujocoWeld3D::set_active(bool p_active) {
	active = p_active;
	_apply_active();
}

PackedStringArray MujocoWeld3D::_get_configuration_warnings() const {
	PackedStringArray w;
	if (node_a.is_empty() && node_b.is_empty()) {
		w.push_back("Set node_a and/or node_b: a MujocoAttachment3D following a body, or a MujocoModel3D. An empty one is the world.");
		return w;
	}
	if (!is_inside_tree()) {
		return w;
	}
	for (int k = 0; k < 2; k++) {
		const NodePath &p = k == 0 ? node_a : node_b;
		if (p.is_empty()) {
			continue;
		}
		Node *n = get_node_or_null(p);
		MujocoAttachment3D *a = Object::cast_to<MujocoAttachment3D>(n);
		if (!a && !Object::cast_to<MujocoModel3D>(n)) {
			w.push_back(vformat("%s must point to a MujocoAttachment3D or a MujocoModel3D.", k == 0 ? "node_a" : "node_b"));
		} else if (a && a->get_body().is_empty()) {
			w.push_back(vformat("The attachment of %s must follow a body (not a site).", k == 0 ? "node_a" : "node_b"));
		}
	}
	return w;
}

void MujocoWeld3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_node_a", "path"), &MujocoWeld3D::set_node_a);
	ClassDB::bind_method(D_METHOD("get_node_a"), &MujocoWeld3D::get_node_a);
	ClassDB::bind_method(D_METHOD("set_node_b", "path"), &MujocoWeld3D::set_node_b);
	ClassDB::bind_method(D_METHOD("get_node_b"), &MujocoWeld3D::get_node_b);
	ClassDB::bind_method(D_METHOD("set_body_a", "body"), &MujocoWeld3D::set_body_a);
	ClassDB::bind_method(D_METHOD("get_body_a"), &MujocoWeld3D::get_body_a);
	ClassDB::bind_method(D_METHOD("set_body_b", "body"), &MujocoWeld3D::set_body_b);
	ClassDB::bind_method(D_METHOD("get_body_b"), &MujocoWeld3D::get_body_b);
	ClassDB::bind_method(D_METHOD("set_type", "type"), &MujocoWeld3D::set_type);
	ClassDB::bind_method(D_METHOD("get_type"), &MujocoWeld3D::get_type);
	ClassDB::bind_method(D_METHOD("set_active", "active"), &MujocoWeld3D::set_active);
	ClassDB::bind_method(D_METHOD("is_active"), &MujocoWeld3D::is_active);
	ClassDB::bind_method(D_METHOD("get_equality"), &MujocoWeld3D::get_equality);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "node_a", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "MujocoAttachment3D,MujocoModel3D"), "set_node_a", "get_node_a");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "body_a"), "set_body_a", "get_body_a");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "node_b", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "MujocoAttachment3D,MujocoModel3D"), "set_node_b", "get_node_b");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "body_b"), "set_body_b", "get_body_b");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "type", PROPERTY_HINT_ENUM, "Weld,Connect"), "set_type", "get_type");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "active"), "set_active", "is_active");
	BIND_ENUM_CONSTANT(TYPE_WELD);
	BIND_ENUM_CONSTANT(TYPE_CONNECT);
}

} // namespace godot_mujoco
