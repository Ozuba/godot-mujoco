// The internal MuJoCo world of one World3D (SPEC §5.5 last paragraph, §6, §7.1), and the
// server object that owns all worlds and drives them from the SceneTree.
#pragma once

#include "mj_util.h"
#include "mujoco_model.h"

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/templates/hash_map.hpp>

#include <vector>

namespace godot {
class SceneTree;
}

namespace godot_mujoco {

using namespace godot;

class MujocoModel3D;
class MujocoWorld;

// World settings (SPEC §5.5). M1 reads them from Project Settings; MujocoWorld properties come in M2.
struct WorldSettings {
	double timestep = 0.002;
	int integrator = mjINT_IMPLICITFAST;
	int solver = mjSOL_NEWTON;
	int iterations = 100;
	double tolerance = 1e-8;
	int cone = mjCONE_PYRAMIDAL;
	double impratio = 1.0;
	Vector3 gravity = Vector3(0, -9.8, 0);
	int step_mode = 0; // 0 PHYSICS_TICK, 1 MANUAL
	int64_t arena_size = 0;

	static WorldSettings from_project_settings();
	static void register_project_settings();
};

// One MujocoModel3D placed in the compiled world. Element maps go from the instance's own
// reference model (MujocoModel::get_reference_model) to ids in the world model.
struct InstanceBinding {
	MujocoModel3D *node = nullptr;
	Ref<MujocoModel> model;
	const mjModel *ref = nullptr;
	String prefix;
	Frame frame; // instance transform * up-axis rotation, in the world frame
	std::vector<int> body, joint, geom, site, actuator, sensor;
	std::vector<int> qpos, dof, sensordata;
	struct Local {
		int world_id;
		mjtNum pos[3];
		mjtNum quat[4];
	};
	std::vector<Local> welded_roots, world_geoms, world_sites;
	bool pending_move = false;
};

class MujocoWorldState {
public:
	uint64_t world_id = 0; // instance id of the World3D
	Vector<MujocoModel3D *> instances;
	MujocoWorld *world_node = nullptr;

	WorldSettings settings;
	mjSpec *root = nullptr;
	std::vector<mjSpec *> child_copies;
	mjVFS vfs;
	bool vfs_ready = false;
	HashMap<String, bool> vfs_prefixes;
	mjModel *m = nullptr;
	mjData *d = nullptr;
	std::vector<InstanceBinding> bindings;
	std::vector<int> body_owner; // world body id -> binding index, -1 for world-owned

	bool dirty = true;
	String dirty_reason = "initial build";
	uint64_t dirty_since_usec = 0;
	uint64_t generation = 0;
	String last_error;

	// Substep accumulator in units of timesteps; keeps the exact remainder (SPEC §7.1 point 4).
	double accumulator = 0.0;
	int64_t substeps_total = 0;
	int64_t ticks = 0;
	int last_substeps = 0;
	double last_step_usec = 0.0;
	double last_compile_msec = 0.0;
	int64_t recompiles = 0;
	bool warned_short_tick = false;
	HashMap<String, bool> warned_options;

	MujocoWorldState();
	~MujocoWorldState();

	void add_instance(MujocoModel3D *p_node);
	void remove_instance(MujocoModel3D *p_node);
	void mark_dirty(const String &p_reason);
	void instance_moved(MujocoModel3D *p_node);

	// Compiles now if changes are pending. Returns true if a model is available.
	bool ensure_compiled();
	void physics_tick(double p_delta);
	void editor_process();
	void write_back();

	InstanceBinding *binding_for(const MujocoModel3D *p_node);
	int binding_index_for(const MujocoModel3D *p_node) const;
	void apply_initial_state(InstanceBinding &b, const String &p_keyframe, bool p_zero_velocity);
	void teleport_instance(InstanceBinding &b, const Transform3D &p_transform);
	void forward();
	double get_sim_time() const { return d ? d->time : 0.0; }
	Error save_mjcf(const String &p_path);
	Dictionary get_stats() const;
	bool is_empty() const { return instances.is_empty() && world_node == nullptr; }

private:
	void _free_compiled();
	void _compile();
	void _apply_moves(bool p_editor);
	bool _add_model_files(const Ref<MujocoModel> &p_model);
	void _emit_compiled(bool p_ok, const String &p_message);
};

// Owns every world and connects them to the SceneTree. Registered as an internal class.
class MujocoServer : public Object {
	GDCLASS(MujocoServer, Object)

	static MujocoServer *singleton;
	HashMap<uint64_t, MujocoWorldState *> worlds;
	SceneTree *tree = nullptr;

	void _on_physics_frame();
	void _on_process_frame();

protected:
	static void _bind_methods() {}

public:
	static MujocoServer *get_singleton() { return singleton; }
	static void create_singleton();
	static void free_singleton();

	MujocoServer();
	~MujocoServer();

	void connect_tree(SceneTree *p_tree);
	MujocoWorldState *get_world(uint64_t p_world, bool p_create);
	void release_world_if_empty(uint64_t p_world);
};

} // namespace godot_mujoco
