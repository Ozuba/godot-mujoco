#include "mujoco_attachment_3d.h"

#include "mj_util.h"
#include "mujoco_model_3d.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

MujocoAttachment3D::MujocoAttachment3D() {
	set_notify_local_transform(true);
}

MujocoModel3D *MujocoAttachment3D::_find_instance() const {
	for (Node *p = get_parent(); p; p = p->get_parent()) {
		if (MujocoModel3D *m = Object::cast_to<MujocoModel3D>(p)) {
			return m;
		}
	}
	return nullptr;
}

void MujocoAttachment3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			instance = _find_instance();
			if (instance) {
				instance->_register_attachment(this);
			}
		} break;
		case NOTIFICATION_EXIT_TREE: {
			if (instance) {
				instance->_unregister_attachment(this);
				instance = nullptr;
			}
			world_id = -1;
			has_target_pose = false;
		} break;
		case NOTIFICATION_LOCAL_TRANSFORM_CHANGED: {
			// In the editor, moving the attachment edits its offset from the body or site.
			if (!writing && offset && has_target_pose && Engine::get_singleton()->is_editor_hint() && is_inside_tree()) {
				offset_transform = target_pose.affine_inverse() * get_global_transform();
			}
		} break;
	}
}

void MujocoAttachment3D::_mj_compiled(const InstanceBinding *b) {
	world_id = -1;
	if (!b) {
		return;
	}
	is_site = body.is_empty() && !site.is_empty();
	String target = is_site ? site : body;
	if (target.is_empty()) {
		return;
	}
	mjtObj type = is_site ? mjOBJ_SITE : mjOBJ_BODY;
	int ref_id = (!is_site && target == "world") ? 0 : mj_name2id(b->ref, type, target.utf8().get_data());
	const std::vector<int> &ids = is_site ? b->site : b->body;
	if (ref_id < 0 || ref_id >= (int)ids.size()) {
		ERR_PRINT(vformat("MujocoAttachment3D '%s': the model has no %s named '%s'.", get_name(), is_site ? "site" : "body", target));
		return;
	}
	world_id = ids[ref_id];
}

void MujocoAttachment3D::_mj_write_back(const InstanceBinding &b) {
	if (world_id < 0 || !b.node) {
		return;
	}
	const mjData *d = b.node->get_world_state()->d;
	target_pose = is_site ? xform_from_mat(d->site_xpos + 3 * world_id, d->site_xmat + 9 * world_id)
						  : xform_from_mat(d->xpos + 3 * world_id, d->xmat + 9 * world_id);
	has_target_pose = true;
	writing = true;
	set_global_transform(offset ? target_pose * offset_transform : target_pose);
	writing = false;
}

void MujocoAttachment3D::set_body(const String &p_body) {
	body = p_body;
	if (!body.is_empty()) {
		site = String();
	}
	if (instance && instance->get_world_state()) {
		if (InstanceBinding *b = instance->get_world_state()->binding_for(instance)) {
			_mj_compiled(b);
			_mj_write_back(*b);
		}
	}
	update_configuration_warnings();
}

void MujocoAttachment3D::set_site(const String &p_site) {
	site = p_site;
	if (!site.is_empty()) {
		body = String();
	}
	if (instance && instance->get_world_state()) {
		if (InstanceBinding *b = instance->get_world_state()->binding_for(instance)) {
			_mj_compiled(b);
			_mj_write_back(*b);
		}
	}
	update_configuration_warnings();
}

void MujocoAttachment3D::set_offset(bool p_offset) {
	offset = p_offset;
}

void MujocoAttachment3D::set_offset_transform(const Transform3D &p_transform) {
	offset_transform = p_transform;
}

PackedStringArray MujocoAttachment3D::_get_configuration_warnings() const {
	PackedStringArray w;
	if (!_find_instance()) {
		w.push_back("MujocoAttachment3D must be a descendant of a MujocoModel3D.");
	}
	if (body.is_empty() == site.is_empty()) {
		w.push_back("Set exactly one of 'body' or 'site'.");
	}
	return w;
}

void MujocoAttachment3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_body", "body"), &MujocoAttachment3D::set_body);
	ClassDB::bind_method(D_METHOD("get_body"), &MujocoAttachment3D::get_body);
	ClassDB::bind_method(D_METHOD("set_site", "site"), &MujocoAttachment3D::set_site);
	ClassDB::bind_method(D_METHOD("get_site"), &MujocoAttachment3D::get_site);
	ClassDB::bind_method(D_METHOD("set_offset", "offset"), &MujocoAttachment3D::set_offset);
	ClassDB::bind_method(D_METHOD("get_offset"), &MujocoAttachment3D::get_offset);
	ClassDB::bind_method(D_METHOD("set_offset_transform", "transform"), &MujocoAttachment3D::set_offset_transform);
	ClassDB::bind_method(D_METHOD("get_offset_transform"), &MujocoAttachment3D::get_offset_transform);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "body"), "set_body", "get_body");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "site"), "set_site", "get_site");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "offset"), "set_offset", "get_offset");
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "offset_transform", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_offset_transform", "get_offset_transform");
}

} // namespace godot_mujoco
