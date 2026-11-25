// MujocoAttachment3D: follows a body or site of its nearest MujocoModel3D ancestor (SPEC §5.3).
#pragma once

#include <godot_cpp/classes/node3d.hpp>

#include "mujoco_handles.h"

namespace godot_mujoco {

using namespace godot;

class MujocoModel3D;
struct InstanceBinding;

class MujocoAttachment3D : public Node3D {
	GDCLASS(MujocoAttachment3D, Node3D)

	String body;
	String site;
	bool offset = true;
	// The authored offset from the body or site (see DECISIONS.md D8). Stored separately from
	// the node's transform, which is driven like BoneAttachment3D's.
	Transform3D offset_transform;

	MujocoModel3D *instance = nullptr;
	int world_id = -1; // world body or site id, resolved at each compile
	bool is_site = false;
	bool has_target_pose = false;
	Transform3D target_pose; // last body or site pose written
	bool writing = false;
	bool contact_monitor = false;
	Ref<MujocoBody> linked; // the body handle whose contact signals are forwarded

	MujocoModel3D *_find_instance() const;
	void _update_contact_link();
	void _on_contact_started(Object *p_other);
	void _on_contact_ended(Object *p_other);

protected:
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

public:
	MujocoAttachment3D();

	void set_body(const String &p_body);
	String get_body() const { return body; }
	void set_site(const String &p_site);
	String get_site() const { return site; }
	void set_offset(bool p_offset);
	bool get_offset() const { return offset; }
	void set_offset_transform(const Transform3D &p_transform);
	Transform3D get_offset_transform() const { return offset_transform; }
	void set_contact_monitor(bool p_enabled);
	bool get_contact_monitor() const { return contact_monitor; }
	Ref<MujocoBody> get_body_handle() const;
	Ref<MujocoSite> get_site_handle() const;

	PackedStringArray _get_configuration_warnings() const override;

	// Internal API.
	void _mj_compiled(const InstanceBinding *b);
	void _mj_write_back(const InstanceBinding &b);
};

} // namespace godot_mujoco
