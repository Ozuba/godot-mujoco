// Handles: lightweight references to elements of an instance (SPEC §5.4).
// A handle stores its instance and element name and resolves the world id lazily, so it stays
// valid across recompiles.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <vector>

namespace godot_mujoco {

using namespace godot;

class MujocoModel3D;
class MujocoWorldState;
struct InstanceBinding;

class MujocoHandle : public RefCounted {
	GDCLASS(MujocoHandle, RefCounted)

protected:
	ObjectID instance_id;
	String name;
	mjtObj type = mjOBJ_UNKNOWN;
	mutable uint64_t cached_generation = UINT64_MAX;
	mutable int cached_id = -1;
	mutable int cached_ref_id = -1;

	static void _bind_methods();

	struct Resolved {
		MujocoWorldState *w = nullptr;
		InstanceBinding *b = nullptr;
		const mjModel *m = nullptr;
		mjData *d = nullptr;
		int id = -1; // world id
		int ref_id = -1; // id in the instance's reference model
	};
	bool resolve(Resolved &r, bool p_error = true) const;
	bool resolve_for_write(Resolved &r) const;

public:
	void _setup(MujocoModel3D *p_instance, const String &p_name, mjtObj p_type);
	bool is_valid() const;
	String get_name() const { return name; }
	MujocoModel3D *get_instance() const;
};

class MujocoBody : public MujocoHandle {
	GDCLASS(MujocoBody, MujocoHandle)

	int _free_joint(const Resolved &r) const;
	bool contact_monitor = false;
	std::vector<int64_t> contacts; // keys of bodies in contact at the last update
	uint64_t contacts_generation = UINT64_MAX;

protected:
	static void _bind_methods();

public:
	Transform3D get_global_transform() const;
	void set_global_transform(const Transform3D &p_transform);
	Vector3 get_linear_velocity() const;
	void set_linear_velocity(const Vector3 &p_velocity);
	Vector3 get_angular_velocity() const;
	void set_angular_velocity(const Vector3 &p_velocity);
	Vector3 get_acceleration() const;
	void apply_force(const Vector3 &p_force, const Vector3 &p_position);
	void apply_torque(const Vector3 &p_torque);
	TypedArray<Dictionary> get_contacts() const;
	double get_mass() const;
	double get_subtree_mass() const;
	Vector3 get_inertia() const;
	void set_contact_monitor(bool p_enabled);
	bool get_contact_monitor() const { return contact_monitor; }
	// Internal: compare the current contacts with the last ones and emit the signals.
	void _update_contacts(MujocoWorldState *w);
};

class MujocoJoint : public MujocoHandle {
	GDCLASS(MujocoJoint, MujocoHandle)

protected:
	static void _bind_methods();

public:
	enum JointType {
		TYPE_FREE = mjJNT_FREE,
		TYPE_BALL = mjJNT_BALL,
		TYPE_SLIDE = mjJNT_SLIDE,
		TYPE_HINGE = mjJNT_HINGE,
	};

	Variant get_position() const;
	void set_position(const Variant &p_value);
	Variant get_velocity() const;
	void set_velocity(const Variant &p_value);
	Variant get_force() const;
	Vector2 get_limits() const;
	int get_type() const;
	int get_qpos_address() const;
	int get_dof_address() const;
};

class MujocoActuator : public MujocoHandle {
	GDCLASS(MujocoActuator, MujocoHandle)

protected:
	static void _bind_methods();

public:
	double get_control() const;
	void set_control(double p_value);
	Vector2 get_control_range() const;
	double get_force() const;
};

class MujocoSite : public MujocoHandle {
	GDCLASS(MujocoSite, MujocoHandle)

protected:
	static void _bind_methods();

public:
	Transform3D get_global_transform() const;
};

class MujocoSensor : public MujocoHandle {
	GDCLASS(MujocoSensor, MujocoHandle)

protected:
	static void _bind_methods();

public:
	PackedFloat64Array get_value() const;
	int get_type() const;
};

class MujocoGeom : public MujocoHandle {
	GDCLASS(MujocoGeom, MujocoHandle)

protected:
	static void _bind_methods();

public:
	Transform3D get_global_transform() const;
	Vector3 get_size() const;
	Vector3 get_friction() const;
	void set_friction(const Vector3 &p_friction);
	int get_collision_layer() const;
	void set_collision_layer(int p_layer);
	int get_collision_mask() const;
	void set_collision_mask(int p_mask);
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoJoint::JointType);
