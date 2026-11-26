// MujocoModel3D: places a MujocoModel in its World3D's MuJoCo world (SPEC §5.2).
#pragma once

#include "mujoco_model.h"
#include "mujoco_visuals.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/templates/hash_map.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoWorldState;
struct InstanceBinding;
class MujocoAttachment3D;
class MujocoBody;
class MujocoJoint;
class MujocoActuator;
class MujocoSite;
class MujocoSensor;
class MujocoGeom;
class MujocoEquality;
class MujocoTendon;

class MujocoModel3D : public Node3D {
	GDCLASS(MujocoModel3D, Node3D)

public:
	enum UpAxis {
		UP_AXIS_Z = 0,
		UP_AXIS_Y = 1,
	};
	enum Visuals {
		VISUALS_NODES = 0,
		VISUALS_SERVER = 1,
		VISUALS_NONE = 2,
	};

private:
	Ref<MujocoModel> model;
	int up_axis = UP_AXIS_Z;
	String keyframe;
	Dictionary initial_joint_positions;
	Dictionary initial_controls;
	Dictionary overrides;
	HashMap<String, Ref<RefCounted>> handle_cache; // one handle object per element (SPEC §5.4)
	int visuals = VISUALS_NODES;
	int visual_groups = 0b111;
	double interaction_radius = 0.0;

	MujocoWorldState *world_state = nullptr;
	Vector<MujocoAttachment3D *> attachments;

	// Internal visual nodes (SPEC §8), never saved with the scene.
	struct VisualItem {
		Node3D *node = nullptr;
		int geom = -1; // world geom id, or -1 for a body-attached Godot visual
		int ref_geom = -1; // geom index in the instance's reference model
		int ref_body = -1; // body index in the reference model (Godot visuals)
		int body = -1; // world body id (Godot visuals)
		Transform3D local; // extra transform after the geom or body pose
	};
	Node3D *visual_root = nullptr;
	Vector<VisualItem> visual_items;
	// Deforming visuals (flexes, spatial tendons, skins), rebuilt every tick in world coordinates (D67).
	struct DynamicVisual {
		MeshInstance3D *node = nullptr;
		Ref<ArrayMesh> mesh;
		int kind = 0; // DYNAMIC_FLEX, DYNAMIC_TENDON, DYNAMIC_SKIN
		int id = -1; // world id
	};
	enum {
		DYNAMIC_FLEX,
		DYNAMIC_TENDON,
		DYNAMIC_SKIN,
	};
	Vector<DynamicVisual> dynamic_visuals;
	bool warned_server_visuals = false;
	PackedStringArray compile_problems; // from the world's last compile, shown as configuration warnings
	VisualMeshCache visual_cache;
	// What the visuals were built from: reused across recompiles when unchanged (SPEC §6.5).
	const void *visuals_ref = nullptr;
	int visuals_built_mode = -1;
	int visuals_built_groups = -1;

	void _on_model_changed();
	void _clear_visuals();
	void _build_visuals(const InstanceBinding &b);
	void _build_dynamic_visuals(const InstanceBinding &b);
	void _update_dynamic_visuals();
	bool _check_runtime_write(const char *p_what) const;

protected:
	static void _bind_methods();
	void _notification(int p_what);
	// Override properties: "<kind>/<name>/<attribute>" (SPEC §5.2).
	bool _get(const StringName &p_name, Variant &r_ret) const;
	bool _set(const StringName &p_name, const Variant &p_value);
	void _get_property_list(List<PropertyInfo> *p_list) const;
	void _validate_property(PropertyInfo &p_property) const;
	bool _property_can_revert(const StringName &p_name) const;
	bool _property_get_revert(const StringName &p_name, Variant &r_property) const;
	template <typename T>
	Ref<T> _handle(const String &p_name, int p_type);
	bool _override_default(const String &p_key, Variant &r_value) const;
	bool _pose_control_key(const String &p_key, bool &r_pose, String &r_name) const;
	bool _initial_default(bool p_pose, const String &p_name, Variant &r_value) const;

public:
	MujocoModel3D();
	~MujocoModel3D();

	void set_model(const Ref<MujocoModel> &p_model);
	Ref<MujocoModel> get_model() const { return model; }
	void set_up_axis(int p_axis);
	int get_up_axis() const { return up_axis; }
	void set_keyframe(const String &p_keyframe);
	String get_keyframe() const { return keyframe; }
	void set_initial_joint_positions(const Dictionary &p_positions);
	Dictionary get_initial_joint_positions() const { return initial_joint_positions; }
	void set_initial_controls(const Dictionary &p_controls);
	Dictionary get_initial_controls() const { return initial_controls; }
	void set_overrides(const Dictionary &p_overrides);
	Dictionary get_overrides() const { return overrides; }
	void set_visuals(int p_visuals);
	int get_visuals() const { return visuals; }
	void set_interaction_radius(double p_radius);
	double get_interaction_radius() const { return interaction_radius; }
	void set_visual_groups(int p_groups);
	int get_visual_groups() const { return visual_groups; }

	Ref<MujocoBody> body(const String &p_name);
	Ref<MujocoJoint> joint(const String &p_name);
	Ref<MujocoActuator> actuator(const String &p_name);
	Ref<MujocoSite> site(const String &p_name);
	Ref<MujocoSensor> sensor(const String &p_name);
	Ref<MujocoGeom> geom(const String &p_name);
	Ref<MujocoEquality> equality(const String &p_name);
	Ref<MujocoTendon> tendon(const String &p_name);

	PackedFloat64Array get_qpos();
	void set_qpos(const PackedFloat64Array &p_values);
	PackedFloat64Array get_qvel();
	void set_qvel(const PackedFloat64Array &p_values);
	PackedFloat64Array get_ctrl();
	void set_ctrl(const PackedFloat64Array &p_values);
	PackedFloat64Array get_sensordata();
	// Dynamics in the instance's dofs (DECISIONS.md D59).
	int get_dof_count();
	PackedFloat64Array get_mass_matrix();
	PackedFloat64Array get_bias_forces();
	PackedFloat64Array inverse_dynamics(const PackedFloat64Array &p_qacc);
	void set_generalized_forces(const PackedFloat64Array &p_forces);
	Vector3 get_center_of_mass();
	void reset(const String &p_keyframe = String());
	void teleport(const Transform3D &p_transform);
	String get_full_name(const String &p_name);

	// Internal API.
	MujocoWorldState *get_world_state() const { return world_state; }
	// Nearest MujocoModel3D ancestor (composition, SPEC §6.2), and the attachment between.
	MujocoModel3D *find_parent_instance() const;
	MujocoAttachment3D *find_attachment_to(const MujocoModel3D *p_parent) const;
	PackedStringArray _get_configuration_warnings() const override;
	// Returns the binding after compiling pending changes, or null.
	InstanceBinding *get_binding();
	void _mj_compiled(const InstanceBinding *b); // b null: removed from the world or failed
	void _mj_write_back(const InstanceBinding &b);
	void _set_compile_problems(const PackedStringArray &p_problems);
	// The generated visual meshes of a world body, with their global transforms (editor highlight).
	void collect_body_meshes(int p_world_body, Vector<Ref<Mesh>> &r_meshes, Vector<Transform3D> &r_transforms) const;
	PackedStringArray get_compile_problems() const { return compile_problems; }
	void _register_attachment(MujocoAttachment3D *p_attachment);
	void _unregister_attachment(MujocoAttachment3D *p_attachment);
	bool _writing_transform = false;
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoModel3D::UpAxis);
VARIANT_ENUM_CAST(godot_mujoco::MujocoModel3D::Visuals);
