// MujocoModel: a resource wrapping one mjSpec (SPEC §5.1).
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/templates/hash_map.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <memory>
#include <mutex>
#include <vector>

namespace godot_mujoco {

using namespace godot;

class MujocoSpecElement;
class MujocoSpecBody;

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
	mjSpec *attach_spec = nullptr; // named_spec without keyframes: what worlds copy and attach
	std::mutex spec_mutex; // compile workers copy specs while the main thread may edit the model
	// named_spec compiled on its own. Shared: world bindings keep the model they were built from alive
	// until they rebind, so reimporting or editing the model never frees it under them.
	std::shared_ptr<mjModel> ref_model;
	bool ref_attempted = false;
	String ref_error;

	uint64_t revision = 0; // any change: instances recompile
	uint64_t files_revision = 0; // file set changes: world VFS prefix
	uint64_t spec_serial = 1; // spec freed or recreated: element wrappers become invalid
	bool spec_modified = false; // edited in code since parsed: mjcf is regenerated on save
	std::vector<mjSpec *> attached_specs; // children copied in with attach(), kept alive with spec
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
	String get_mjcf() const;
	void set_files(const Dictionary &p_files);
	Dictionary get_files() const { return files; }
	void set_godot_visuals(const Array &p_visuals);
	Array get_godot_visuals() const { return godot_visuals; }
	void set_import_log(const String &p_log) { import_log = p_log; }
	String get_import_log() const { return import_log; }
	void set_default_up_axis(int p_axis) { default_up_axis = p_axis; }
	int get_default_up_axis() const { return default_up_axis; }

	String to_mjcf();
	Error save_mjcf(const String &p_path);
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
	std::shared_ptr<mjModel> get_reference_model_shared();
	// Cached copy of the named spec without keyframes (deleting them is slow, ~20 ms per model).
	mjSpec *get_attach_spec();
	// Thread-safe copies, for compile workers (null if the cached specs aren't built).
	mjSpec *copy_attach_spec();
	mjSpec *copy_named_spec();
	String get_reference_error() const { return ref_error; }
	uint64_t get_revision() const { return revision; }
	// Prefix under which this model's files live in a world's merged VFS.
	String get_vfs_prefix() const;
	HashMap<String, Ref<ArrayMesh>> &get_visual_mesh_cache() { return visual_mesh_cache; }

	PackedStringArray _names_of(mjtObj type);

	// Spec editing (SPEC §5.6).
	uint64_t get_spec_serial() const { return spec_serial; }
	void _spec_edited();
	Ref<MujocoSpecBody> get_world_body();
	Ref<MujocoSpecElement> find(const String &p_kind, const String &p_name);
	Ref<MujocoSpecBody> find_body(const String &p_name);
	Ref<MujocoSpecElement> find_joint(const String &p_name) { return find("joint", p_name); }
	Ref<MujocoSpecElement> find_geom(const String &p_name) { return find("geom", p_name); }
	Ref<MujocoSpecElement> find_site(const String &p_name) { return find("site", p_name); }
	Ref<MujocoSpecElement> find_actuator(const String &p_name) { return find("actuator", p_name); }
	Ref<MujocoSpecElement> find_sensor(const String &p_name) { return find("sensor", p_name); }
	Ref<MujocoSpecElement> find_tendon(const String &p_name) { return find("tendon", p_name); }
	Ref<MujocoSpecElement> find_equality(const String &p_name) { return find("equality", p_name); }
	Ref<MujocoSpecElement> find_keyframe(const String &p_name) { return find("key", p_name); }
	Ref<MujocoSpecElement> find_mesh(const String &p_name) { return find("mesh", p_name); }
	Ref<MujocoSpecElement> find_material(const String &p_name) { return find("material", p_name); }
	TypedArray<MujocoSpecElement> get_elements(const String &p_kind);
	Ref<MujocoSpecElement> add_actuator(const String &p_name = String());
	Ref<MujocoSpecElement> add_sensor(const String &p_name = String());
	Ref<MujocoSpecElement> add_tendon(const String &p_name = String());
	Ref<MujocoSpecElement> add_equality(const String &p_name = String());
	Ref<MujocoSpecElement> add_keyframe(const String &p_name = String());
	Ref<MujocoSpecElement> add_material(const String &p_name = String());
	Ref<MujocoSpecElement> add_exclude(const String &p_name = String());
	Ref<MujocoSpecElement> add_mesh(const String &p_name, const PackedVector3Array &p_vertices, const PackedInt32Array &p_faces);
	Ref<MujocoSpecElement> attach(const Ref<MujocoModel> &p_child, const Ref<MujocoSpecElement> &p_at, const String &p_prefix);
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoModel::UpAxis);
