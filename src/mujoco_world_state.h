// The internal MuJoCo world of one World3D (SPEC §5.5 last paragraph, §6, §7.1), and the
// server object that owns all worlds and drives them from the SceneTree.
#pragma once

#include "mj_util.h"
#include "mujoco_model.h"
#include "mujoco_static.h"

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/templates/hash_map.hpp>

#include <atomic>
#include <string>
#include <thread>
#include <memory>
#include <unordered_map>
#include <vector>

namespace godot {
class SceneTree;
class CollisionObject3D;
}

namespace godot_mujoco {

using namespace godot;

class MujocoModel3D;
class MujocoWorld;
class MujocoAttachment3D;
class MujocoController;
class MujocoBody;

// World settings (SPEC §5.5): Project Settings, replaced by MujocoWorld properties when present.
struct WorldSettings {
	double timestep = 0.002;
	int integrator = mjINT_IMPLICITFAST;
	int solver = mjSOL_NEWTON;
	int iterations = 100;
	double tolerance = 1e-8;
	int cone = mjCONE_PYRAMIDAL;
	double impratio = 1.0;
	bool custom_gravity = false;
	Vector3 gravity = Vector3(0, -9.8, 0);
	int step_mode = 0; // 0 PHYSICS_TICK, 1 MANUAL
	bool paused = false;
	int64_t arena_size = 0;
	bool share_static_geometry = true;
	int64_t share_layers = 1;
	double share_radius = 0.0;
	bool proxies = true;
	int64_t mirror_layers = 1;
	Dictionary mirror_pool; // primitive type name -> spare count (SPEC §7.3)
	int64_t adoptable_layers = 1;
	Dictionary adoption_pool; // primitive type name -> spare count (SPEC §7.5)
	double release_speed = 0.05;
	bool threaded = false; // SPEC §7.6
	int64_t release_ticks = 30;
	bool background_recompile = true;
	int coupling = 1; // 0 KINEMATIC, 1 REACTION (DECISIONS.md D53)
	Dictionary coupling_pool; // primitive type name -> spare count

	static WorldSettings from_project_settings();
	static void register_project_settings();
	void write_options(mjOption &o) const;
};

// One MujocoModel3D placed in the compiled world. Element maps go from the instance's own
// reference model to ids in the world model.
struct InstanceBinding {
	MujocoModel3D *node = nullptr;
	mjSpec *plan_copy = nullptr; // the compile job's copy of its spec (owned by the job), for isolation
	Ref<MujocoModel> model;
	const mjModel *ref = nullptr;
	std::shared_ptr<mjModel> ref_hold; // keeps the model's shared reference model alive while bound
	mjModel *own_ref = nullptr; // per-instance reference model, with structural overrides
	String prefix;
	// Root instances: instance transform * up-axis rotation, in the world frame.
	// Nested instances: attachment frame relative to the parent body (SPEC §6.2).
	Frame frame;
	int parent = -1; // binding index of the parent instance, -1 for root instances
	MujocoAttachment3D *attachment = nullptr;
	bool attached_to_world_body = false;
	std::vector<int> body, joint, geom, site, actuator, sensor, tendon;
	std::vector<int> qpos, dof, sensordata;
	struct Local {
		int world_id;
		mjtNum pos[3];
		mjtNum quat[4];
	};
	std::vector<Local> welded_roots, world_geoms, world_sites;
	bool pending_move = false;
	// Compile plan, recorded on the main thread and carried out on the compile worker.
	std::string plan_target; // parent body (full world name), "" for the root world body
	std::string plan_vfs_prefix;
	Dictionary plan_overrides;
	String plan_name;
	bool plan_failed = false;
	PackedStringArray plan_messages; // this instance's compile errors and override warnings, for its node
	const std::vector<int> *ids_for(mjtObj p_type) const;
};

class MujocoWorldState {
public:
	uint64_t world_id = 0; // instance id of the World3D
	Vector<MujocoModel3D *> instances;
	Vector<MujocoController *> controllers;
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
	std::vector<int> geom_owner; // world geom id -> binding index

	bool dirty = true;
	String dirty_reason = "initial build";
	uint64_t dirty_since_usec = 0;
	uint64_t generation = 0;
	String last_error;
	bool in_step = false; // inside mj_step: no compiles, no extra forwards
	bool constants_pending = false;

	// Substep accumulator in units of timesteps; keeps the exact remainder (SPEC §7.1 point 4).
	double accumulator = 0.0;
	int64_t substeps_total = 0;
	int64_t ticks = 0;
	int last_substeps = 0;
	double last_step_usec = 0.0; // the substeps (mj_step) of the last tick
	double last_sync_usec = 0.0; // write-back, proxies, contacts of the last tick
	double last_tick_usec = 0.0; // the whole tick, including adoption and mirrors
	double last_compile_msec = 0.0;
	int64_t recompiles = 0;
	bool warned_short_tick = false;

	// MuJoCo errors and warnings during stepping (DECISIONS.md D78).
	bool halted = false; // a MuJoCo error stopped the world; reset(), load_state() or a recompile resume it
	String step_error; // a failed guarded step's message (set on the worker in threaded mode)
	String last_simulation_error;
	int64_t simulation_errors = 0;
	int warnings_new[mjNWARNING] = {}; // since the last report (the worker adds to it)
	int64_t warnings_total[mjNWARNING] = {};
	HashMap<String, bool> warned_options;

	// Bodies with contact_monitor on (SPEC §5.4).
	Vector<Ref<MujocoBody>> monitored;

	// Shared static geometry (SPEC §6.4).
	std::vector<StaticWatch> static_watched;
	std::vector<ObjectID> geom_static; // world geom id -> StaticBody3D it was shared from
	int static_geom_count = 0;

	// Mirrors (SPEC §7.3): mocap bodies following moving Godot bodies. Bodies present at compile
	// time have exact mirrors compiled in; later ones take spare mocap bodies from the pool.
	struct PoolSlot {
		int type = -1; // mjtGeom
		int body = -1;
		int mocap = -1;
		int geom = -1;
		bool used = false;
	};
	std::vector<PoolSlot> mirror_slots;
	struct MirrorPart {
		int mocap = -1;
		Frame local; // relative to the Godot body
		int slot = -1; // pool slot, -1 for a compiled-in mirror body
	};
	struct Mirror {
		ObjectID node;
		RID rid;
		std::vector<MirrorPart> parts;
		std::vector<int> geoms; // world geom ids (compiled or pool)
		uint32_t layer = 0;
		uint32_t mask = 0;
		int shape_count = 0;
		mjtNum pos[3] = { 0, 0, 0 };
		mjtNum quat[4] = { 1, 0, 0, 0 };
		mjtNum lin[3] = { 0, 0, 0 };
		mjtNum ang[3] = { 0, 0, 0 };
	};
	std::vector<Mirror> mirrors;
	std::vector<ObjectID> pending_mirrors; // added or changed since the last tick

	// Adoption (SPEC §7.5): Godot RigidBody3Ds handed to MuJoCo inside interaction volumes.
	struct AdoptSlot {
		int type = -1; // mjtGeom for pool spares, -1 for exact slots
		String exact_key; // exact slots: the shapes they were built for
		int body = -1;
		int qpos = -1;
		int dof = -1;
		bool used = false;
		std::vector<Frame> geom_local; // exact slots: the geoms' compiled poses on the Godot body
	};

	// Reaction coupling (DECISIONS.md D53): free spares for Godot rigid bodies near MuJoCo bodies.
	struct CoupleSlot {
		int type = -1; // mjtGeom for pool spares, -1 for exact slots
		String exact_key; // exact slots: the shapes they were built for (D64)
		int body = -1;
		int qpos = -1;
		int dof = -1;
		int geom = -1; // the first geom
		int geom_count = 0;
		bool used = false;
		std::vector<Frame> geom_local; // exact slots: the geoms' compiled poses on the Godot body
	};

	// Background recompiles (SPEC §6.5): prepared on the main thread, compiled on a worker,
	// swapped in at the start of a tick. The old model keeps simulating meanwhile.
	struct CompileJob {
		bool active = false;
		std::atomic<bool> done{ false };
		std::thread thread;
		mjSpec *root = nullptr;
		mjModel *m = nullptr;
		std::vector<mjSpec *> child_copies;
		std::vector<InstanceBinding> bindings;
		WorldSettings settings;
		std::vector<StaticWatch> static_watched;
		std::vector<PoolSlot> slots;
		std::vector<AdoptSlot> adopt_slots;
		std::vector<CoupleSlot> couple_slots;
		std::vector<std::pair<String, ObjectID>> static_geoms;
		std::vector<MirrorRecord> mirror_records;
		std::vector<MujocoModel3D *> order, failed;
		// Instances whose spec doesn't compile on its own with the world's options, found after the
		// combined compile failed (DECISIONS.md D57).
		std::vector<std::pair<MujocoModel3D *, String>> culprits;
		// Instances left out while planning (main thread), with why: shown on their nodes.
		std::vector<std::pair<MujocoModel3D *, String>> plan_problems;
		struct Equality {
			String name;
			int type;
			MujocoModel3D *inst_a, *inst_b;
			String body_a, body_b;
		};
		std::vector<Equality> equalities;
		String errors, reason;
		uint64_t t0 = 0;
		bool editor = false;
	};
	CompileJob job;

	std::vector<AdoptSlot> adopt_slots;
	struct ExactShapes {
		std::vector<ShapeDesc> shapes;
		int slots = 0; // how many bodies with these shapes need a slot at once
	};
	HashMap<String, ExactShapes> exact_registry; // survives recompiles
	// What the stepping code accumulates per coupled spare (static impulses, D61). Its own list, built
	// before a step and folded into `coupled` after it: with threaded stepping the worker reads it while
	// the main thread may couple or uncouple bodies (a freed body uncouples at once).
	struct StaticAccumulator {
		ObjectID node;
		int body = -1;
		mjtNum Js[3] = { 0, 0, 0 };
		mjtNum Ls[3] = { 0, 0, 0 };
		bool touched = false;
		bool touched_flex = false;
	};
	std::vector<StaticAccumulator> static_acc;
	HashMap<String, ExactShapes> couple_exact_registry; // coupling's exact slots (D64), likewise
	struct Adopted {
		ObjectID node;
		RID rid;
		int slot = -1;
		int quiet_ticks = 0;
		bool in_volume = true;
		Frame P; // the spare's frame on the Godot body: its center of mass and principal axes
	};
	std::vector<Adopted> adopted;
	// An adopted body carried across a recompile.
	struct AdoptCarry {
		Adopted a;
		int type;
		String exact_key;
		mjtNum qpos[7], qvel[6];
		mjtNum mass, inertia[3], ipos[3], iquat[4], gravcomp, invweight[2];
		mjtNum gsize[3], gpos[3], gquat[4];
		int contype, conaffinity; // contact parameters are re-read from the body (D65)
	};
	RID query_sphere;
	bool warned_adopt_pool_empty = false;
	Dictionary last_handover; // momentum check of the last handover (tests, debugging)
	int64_t adoptions = 0;
	int64_t releases = 0;

	// Reaction coupling (DECISIONS.md D53): a Godot rigid body near MuJoCo bodies is represented by a
	// free spare with its mass and inertia instead of a massless mocap mirror. Each tick the spare
	// starts from the Godot body's state, MuJoCo resolves the contacts with both masses, and the
	// spare's momentum change goes back to the Godot body as an impulse.
	std::vector<CoupleSlot> couple_slots;
	struct Coupled {
		ObjectID node;
		RID rid;
		int slot = -1;
		double mass = 0;
		double radius = 0;
		mjtNum v0[3] = { 0, 0, 0 }; // center of mass velocity when the step started
		mjtNum L0[3] = { 0, 0, 0 }; // angular momentum about the world origin then
		mjtNum c0[3] = { 0, 0, 0 }; // center of mass then
		mjtNum w0[3] = { 0, 0, 0 }; // angular velocity then
		// Impulse from shared static geometry over the step, and its moment about the origin: MuJoCo
		// resolves the spare against the floor (so a robot can't push it through), but that part isn't
		// sent to Godot, which resolves the body against the floor itself (DECISIONS.md D61).
		mjtNum Js[3] = { 0, 0, 0 };
		mjtNum Ls[3] = { 0, 0, 0 };
		bool touched = false; // touched a MuJoCo body (not shared static geometry) during the step
		bool touched_flex = false; // touched a flex during the step (D74)
		double gravity_scale = 1.0;
		bool started = false; // a step has run from v0 / L0
		int far_ticks = 0;
		Frame P; // the spare's frame on the Godot body (center of mass, principal axes)
		std::vector<RID> exceptions; // Godot collision exceptions (proxies, adopted bodies)
	};
	std::vector<Coupled> coupled;
	bool warned_couple_pool_empty = false;
	int64_t couplings = 0;
	// Instances left out of the world because they don't compile (DECISIONS.md D57), until their model,
	// overrides or the world's options change.
	struct Isolation {
		uint64_t revision = 0;
		String overrides;
		String options;
		String error;
	};
	HashMap<ObjectID, Isolation> isolated;
	String _options_key() const;
	void _find_culprits(CompileJob &p_job);
	// Equalities between bodies of different instances (MujocoWorld.add_weld / add_connect; DECISIONS.md
	// D60): added to the world spec after the instances are attached, kept across recompiles.
	struct WorldEquality {
		String name; // world element name
		int type = mjEQ_WELD;
		ObjectID inst_a, inst_b; // null: the world body
		String body_a, body_b; // instance-local body names
	};
	std::vector<WorldEquality> world_equalities;
	int64_t world_equality_counter = 0;
	// Scratch data for inverse dynamics, one per thread that may call it (main, stepping worker).
	mjData *scratch_main = nullptr;
	mjData *scratch_step = nullptr;
	mjData *scratch_data();
	void write_qfrc(mjData *p_data, int p_dof, double p_value);
	double last_tick_delta = 0.0; // Godot's physics step of the current tick
	bool in_threaded_prepare = false; // _threaded_tick: d is the simulation data (writes go to it)
	Vector3 last_coupling_impulse; // sum of the impulses applied in the last tick (tests, debugging)
	// Old models, data and specs from swaps, freed off the main thread by the next compile job.
	std::vector<mjModel *> garbage_models;
	std::vector<mjData *> garbage_data;
	std::vector<mjSpec *> garbage_specs;
	int64_t background_compiles = 0;
	bool warned_pool_empty = false;
	int64_t pool_assignments = 0;

	// Threaded stepping (SPEC §7.6): the worker steps d_back while the main thread and handles read d
	// (the latest results, one tick older). Controls and forces written meanwhile are logged and
	// replayed onto d_back at the next tick; state writes synchronize.
	mjData *d_back = nullptr;
	std::thread step_thread;
	struct WriteOp {
		int kind; // 0: ctrl = v[0], 1: xfrc_applied += v[0..5], 2: qfrc_applied = v[0]
		int index;
		mjtNum v[6];
	};
	std::vector<WriteOp> write_log;
	bool state_dirty = false;
	bool warned_threaded_controllers = false;

	// Proxies (SPEC §7.2): kinematic bodies in Godot's physics server following MuJoCo bodies.
	struct Proxy {
		RID body;
		std::vector<RID> shapes;
		int world_body = -1; // 0: an instance's static geoms (on MuJoCo's world body)
		int flex = -1; // a flex's surface, rebuilt every tick (D67)
		bool backface = false;
		Ref<MujocoBody> handle;
		// World proxies: each shape's geom and its pose relative to the geom, to follow a moved
		// welded instance (the proxy body itself stays at the origin).
		struct WorldShape {
			int geom;
			Transform3D rel;
		};
		std::vector<WorldShape> world_shapes;
	};
	std::vector<Proxy> proxies;
	// Debug draw: unique edges per mesh (vertex id pairs), [0] its faces, [1] its convex hull (D71).
	std::vector<std::vector<int>> debug_mesh_edges[2];
	uint64_t debug_edges_generation = UINT64_MAX;
	std::vector<char> debug_flex_body; // world body id -> 1 for flex vertex and node bodies
	// Convex proxy shapes of meshes, kept across recompiles (key: model, file revision, mesh).
	HashMap<String, RID> proxy_shape_cache;

	MujocoWorldState();
	~MujocoWorldState();

	void add_instance(MujocoModel3D *p_node);
	void remove_instance(MujocoModel3D *p_node);
	void add_controller(MujocoController *p_controller);
	void remove_controller(MujocoController *p_controller);
	void mark_dirty(const String &p_reason);
	void instance_moved(MujocoModel3D *p_node);
	// An override of p_node changed: written to mjModel at runtime when possible (SPEC §6.5).
	void override_changed(MujocoModel3D *p_node, const String &p_key);
	// keyframe, initial_joint_positions or initial_controls changed: re-applied in the editor
	// (which never steps); at runtime they take effect on reset() or when the instance is added.
	void initial_state_changed(MujocoModel3D *p_node);
	// The MujocoWorld node's settings changed: options are written directly, no recompile.
	void settings_changed(bool p_needs_recompile);

	// Applies pending changes: swaps in a finished background compile, or starts one. With
	// p_force_sync (or when there's no model yet, in MANUAL mode, in the editor, or with
	// background_recompile off) it compiles before returning. Returns true if a model is available.
	bool ensure_compiled(bool p_force_sync = false);
	bool is_compiling() const { return job.active; }
	void physics_tick(double p_delta);
	void manual_step(int p_substeps);
	void editor_process();
	void write_back();

	InstanceBinding *binding_for(const MujocoModel3D *p_node);
	int binding_index_for(const MujocoModel3D *p_node) const;
	void apply_initial_state(InstanceBinding &b, const String &p_keyframe, bool p_zero_velocity);
	void teleport_instance(InstanceBinding &b, const Transform3D &p_transform);
	void forward();
	void resume(); // clears halted (D78)
	double get_sim_time() const { return d ? d->time : 0.0; }
	Error save_mjcf(const String &p_path);
	PackedByteArray save_state();
	Error load_state(const PackedByteArray &p_state);
	Dictionary get_stats() const;
	Array get_contact_pairs() const;
	Dictionary cast_ray(const Vector3 &p_from, const Vector3 &p_to, bool p_include_static, const Ref<MujocoBody> &p_exclude, int p_groups);
	bool adopt(Node *p_body, bool p_report_failure = true);
	bool _adopt(Node *p_body, bool p_report_failure);
	void release(Node *p_body);
	Array get_adopted_bodies() const;
	bool is_empty() const { return instances.is_empty() && world_node == nullptr; }
	// Frees the PhysicsServer3D objects (proxies, their shapes, the query sphere) while the World3D's
	// space still exists: at quit, the world state outlives the World3D, and freeing a body after
	// its space crashes Jolt.
	void free_server_objects();
	void run_controllers();
	void update_debug_draw(); // SPEC §5.5 debug_draw
	// Threading helpers (SPEC §7.6). data_for_caller() is the data a handle on this thread must use:
	// the stepping data inside a controller, otherwise d.
	mjData *data_for_caller() const;
	bool threaded_active() const { return d_back != nullptr; }
	void wait_step();
	void sync_threaded(); // waits for the step and makes d the latest state
	void begin_state_write(); // before writing qpos/qvel/... from the main thread
	void write_ctrl(mjData *p_data, int p_actuator, double p_value);
	void add_xfrc(mjData *p_data, int p_body, const mjtNum p_wrench[6]);
	void wait_for_model_write() { wait_step(); } // before writing mjModel from the main thread
	// Marks the world dirty if a shared static body moved or changed (SPEC §6.4), or a mirrored body's
	// layers or shapes changed.
	void poll_static();
	void static_scene_changed() { mark_dirty("shared static geometry changed"); }
	// A body that may be mirrored entered, left or changed (SPEC §7.3): handled through the pool.
	void mirror_node_added(Node *p_node);
	void mirror_node_removed(Node *p_node);

private:
	void _free_compiled(bool p_defer = false);
	void _free_garbage();
	void _compile(); // synchronous
	void _prepare_compile();
	void _start_background_compile();
	void _wait_compile();
	void _finish_compile();
	void _build_instances(CompileJob &p_job);
	static void _place_world_flex_points(mjSpec *p_spec, const Frame &p_frame, bool p_nested, const String &p_name, String &r_errors);
	void _apply_moves(bool p_editor);
	void _physics_tick(double p_delta);
	bool _add_model_files(const Ref<MujocoModel> &p_model);
	void _emit_compiled(bool p_ok, const String &p_message);
	void _publish_problems(const std::unordered_map<MujocoModel3D *, PackedStringArray> &p_problems);
	void _resolve_settings();
	void _update_gravity();
	bool _should_step() const;
	void _advance(int p_substeps);
	bool _step_substeps(mjData *p_data, int p_substeps);
	bool _forward_guarded(mjData *p_data);
	bool _report_step_problems();
	String forward_error; // a failed main-thread mj_forward outside a tick, reported by the next one
	void _forward_main();
	void _report_pending();
	void _restart_from_initial_state();
	void _update_contacts();
	uint64_t _signature() const;
	bool _nested_frame(const InstanceBinding &b, Frame &r_frame) const;
	bool _use_background() const;
	void _create_proxies();
	void _free_proxies();
	void _update_proxies();
	void _read_mirrors();
	void _process_pending_mirrors();
	bool _assign_pool_mirror(CollisionObject3D *p_body);
	void _release_mirror(size_t p_index);
	int _mirror_index(ObjectID p_node) const;
	void _add_pool_spares(mjSpec *p_spec);
	void _bind_pool_spares();
	void _add_coupling_slots(mjSpec *p_spec, const std::vector<String> &p_mirror_bodies);
	void _bind_coupling_slots();
	void _couple_begin(mjData *p_data);
	void _couple_end(mjData *p_data, int p_substeps);
	void _accumulate_static_impulses(mjData *p_data); // after each substep
	void _fold_static_impulses(); // after the step, into `coupled`
	int static_body = -1; // the "__static" body (shared Godot static geometry), or -1
	bool _couple(size_t p_mirror);
	void _uncouple(size_t p_index);
	void _uncouple_all();
	int _coupled_index(ObjectID p_node) const;
	void _add_adoption_slots(mjSpec *p_spec);
	void _bind_adoption_slots();
	void _adoption_pass();
	void _drive_adopted();
	void _release_index(size_t p_index, bool p_emit);
	int _adopted_index(ObjectID p_node) const;
	void _capture_adopted(std::vector<AdoptCarry> &r_carry) const;
	void _restore_adopted(const std::vector<AdoptCarry> &p_carry);
	void _place_mirrors(mjData *p_data, double p_dt_since_tick);
	bool _use_threaded();
	void _threaded_tick(double p_delta);
	void _replay_log(mjData *p_data);
};

// Owns every world and connects them to the SceneTree. Registered as an internal class.
class MujocoServer : public Object {
	GDCLASS(MujocoServer, Object)

	static MujocoServer *singleton;
	HashMap<uint64_t, MujocoWorldState *> worlds;
	SceneTree *tree = nullptr;

	void _on_physics_frame();
	void _on_process_frame();
	void _on_node_added(Node *p_node);
	void _on_node_removed(Node *p_node);
	MujocoWorldState *_world_of(Node *p_node);
	void _on_static_shape_changed();
	bool monitors_added = false;
	void _add_monitors();
	void _remove_monitors();
	double _monitor(const String &p_key, double p_scale) const;

protected:
	static void _bind_methods() {}

public:
	static MujocoServer *get_singleton() { return singleton; }
	static void create_singleton();
	static void free_singleton();

	MujocoServer();
	~MujocoServer();

	SceneTree *get_tree() const { return tree; }
	void connect_tree(SceneTree *p_tree);
	MujocoWorldState *get_world(uint64_t p_world, bool p_create);
	void release_world_if_empty(uint64_t p_world);
	void watch_shape(const Ref<Resource> &p_shape);
};

} // namespace godot_mujoco
