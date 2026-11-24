// MujocoModel: a resource wrapping one mjSpec (SPEC §5.1).
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/templates/hash_map.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoModel : public Resource {
	GDCLASS(MujocoModel, Resource)

public:
	enum UpAxis {
		UP_AXIS_Z = 0,
		UP_AXIS_Y = 1,
	};

private:
	// Serialized state: everything a model needs, so it works from a .pck (SPEC §5.1).
	String mjcf;
	Dictionary files; // VFS path -> PackedByteArray
	Array godot_visuals; // [{body, transform, scene}] recorded by importers (SPEC §5.1.1)
	String import_log;
	int default_up_axis = UP_AXIS_Z;

	// Runtime state, rebuilt lazily from the serialized state.
	mjSpec *spec = nullptr;
	mjVFS vfs;
	bool vfs_ready = false;
	bool parse_attempted = false;
	String parse_error;

	mjSpec *named_spec = nullptr; // copy where every element has a name (see named_copy())
	mjModel *ref_model = nullptr; // named_spec compiled on its own
	bool ref_attempted = false;
	String ref_error;

	uint64_t revision = 0;
	HashMap<String, Ref<ArrayMesh>> visual_mesh_cache;

	void _invalidate();
	void _free_runtime();
	bool _ensure_vfs();

protected:
	static void _bind_methods();

public:
	MujocoModel();
	~MujocoModel();

	static Ref<MujocoModel> from_string(const String &p_xml);

	void set_mjcf(const String &p_mjcf);
	String get_mjcf() const { return mjcf; }
	void set_files(const Dictionary &p_files);
	Dictionary get_files() const { return files; }
	void set_godot_visuals(const Array &p_visuals);
	Array get_godot_visuals() const { return godot_visuals; }
	void set_import_log(const String &p_log) { import_log = p_log; }
	String get_import_log() const { return import_log; }
	void set_default_up_axis(int p_axis) { default_up_axis = p_axis; }
	int get_default_up_axis() const { return default_up_axis; }

	String to_mjcf();
	String validate();
	PackedStringArray get_body_names();
	PackedStringArray get_joint_names();
	PackedStringArray get_actuator_names();
	PackedStringArray get_site_names();
	PackedStringArray get_sensor_names();
	PackedStringArray get_keyframe_names();

	// Internal API (used by the world, instances and importers).
	bool ensure_parsed();
	String get_parse_error() const { return parse_error; }
	mjSpec *get_spec();
	const mjVFS *get_vfs();
	// Spec copy where unnamed bodies, joints, geoms, sites, actuators and sensors get internal
	// names ("__body3"), so world elements can be mapped back to the model by name.
	mjSpec *get_named_spec();
	// get_named_spec() compiled on its own. Defines the instance's own ordering of qpos, qvel,
	// ctrl and sensordata, and its keyframes. Null on error (see get_reference_error()).
	const mjModel *get_reference_model();
	String get_reference_error() const { return ref_error; }
	uint64_t get_revision() const { return revision; }
	// Prefix under which this model's files live in a world's merged VFS.
	String get_vfs_prefix() const;
	HashMap<String, Ref<ArrayMesh>> &get_visual_mesh_cache() { return visual_mesh_cache; }

	PackedStringArray _names_of(mjtObj type);
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoModel::UpAxis);
