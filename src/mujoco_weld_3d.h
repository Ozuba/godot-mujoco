// MujocoWeld3D: a weld or connect constraint between two MuJoCo bodies placed in the scene, the way a
// Joint3D connects two Godot bodies (DECISIONS.md D63).
#pragma once

#include "mujoco_handles.h"

#include <godot_cpp/classes/node3d.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoWeld3D : public Node3D {
	GDCLASS(MujocoWeld3D, Node3D)

public:
	enum Type {
		TYPE_WELD,
		TYPE_CONNECT,
	};

private:
	NodePath node_a;
	NodePath node_b;
	String body_a;
	String body_b;
	Type type = TYPE_WELD;
	bool active = true;

	Ref<MujocoEquality> equality;
	uint64_t world = 0; // the MuJoCo world the equality was added to
	bool pending = false; // waiting for the recompile that adds the constraint

	Ref<MujocoBody> _resolve(const NodePath &p_path, const String &p_body, bool &r_ok) const;
	void _create();
	void _destroy();
	void _recreate();
	void _apply_active();

protected:
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

public:
	void set_node_a(const NodePath &p_path);
	NodePath get_node_a() const { return node_a; }
	void set_node_b(const NodePath &p_path);
	NodePath get_node_b() const { return node_b; }
	void set_body_a(const String &p_body);
	String get_body_a() const { return body_a; }
	void set_body_b(const String &p_body);
	String get_body_b() const { return body_b; }
	void set_type(Type p_type);
	Type get_type() const { return type; }
	void set_active(bool p_active);
	bool is_active() const { return active; }
	Ref<MujocoEquality> get_equality() const { return equality; }

	PackedStringArray _get_configuration_warnings() const override;
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoWeld3D::Type);
