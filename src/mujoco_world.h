// MujocoWorld: optional node with the settings of its World3D's MuJoCo world (SPEC §5.5).
#pragma once

#include "mujoco_handles.h"

#include "mujoco_world_state.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/variant/node_path.hpp>

namespace godot_mujoco {

using namespace godot;

// World-level equality constraints between bodies of any instances (also used by MujocoWeld3D).
Ref<MujocoEquality> add_world_equality(MujocoWorldState *s, int p_type, const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b);
void remove_world_equality(MujocoWorldState *s, const Ref<MujocoEquality> &p_equality);

class MujocoWorld : public Node {
	GDCLASS(MujocoWorld, Node)

public:
	enum Integrator {
		INTEGRATOR_EULER = mjINT_EULER,
		INTEGRATOR_RK4 = mjINT_RK4,
		INTEGRATOR_IMPLICIT = mjINT_IMPLICIT,
		INTEGRATOR_IMPLICITFAST = mjINT_IMPLICITFAST,
	};
	enum Solver {
		SOLVER_PGS = mjSOL_PGS,
		SOLVER_CG = mjSOL_CG,
		SOLVER_NEWTON = mjSOL_NEWTON,
	};
	enum Cone {
		CONE_PYRAMIDAL = mjCONE_PYRAMIDAL,
		CONE_ELLIPTIC = mjCONE_ELLIPTIC,
	};
	enum DebugDraw {
		DEBUG_GEOMS = 1,
		DEBUG_COLLISION_GEOMS = 2,
		DEBUG_CONTACTS = 4,
		DEBUG_CONTACT_FORCES = 8,
		DEBUG_CENTERS_OF_MASS = 16,
		DEBUG_JOINT_AXES = 32,
		DEBUG_INTERACTION_VOLUMES = 64,
		DEBUG_ADOPTED_BODIES = 128,
		DEBUG_BODY_FRAMES = 256,
		DEBUG_SITES = 512,
	};
	enum Warning {
		WARNING_INERTIA = mjWARN_INERTIA,
		WARNING_CONTACT_FULL = mjWARN_CONTACTFULL,
		WARNING_CONSTRAINT_FULL = mjWARN_CNSTRFULL,
		WARNING_BAD_QPOS = mjWARN_BADQPOS,
		WARNING_BAD_QVEL = mjWARN_BADQVEL,
		WARNING_BAD_QACC = mjWARN_BADQACC,
		WARNING_BAD_CTRL = mjWARN_BADCTRL,
	};
	enum StepMode {
		STEP_MODE_PHYSICS_TICK = 0,
		STEP_MODE_MANUAL = 1,
	};

private:
	uint64_t registered_world = 0; // World3D instance id
	bool duplicate = false;
	WorldSettings values; // initialized from Project Settings
	NodePath options_source;
	int debug_draw = 0;
	MeshInstance3D *debug_mesh = nullptr;

	MujocoWorldState *_state() const;
	void _changed(bool p_recompile = false);

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	MujocoWorld();

	const WorldSettings &get_values() const { return values; }
	MujocoModel3D *get_options_source_instance() const;

	void set_timestep(double p_v);
	double get_timestep() const { return values.timestep; }
	void set_integrator(int p_v);
	int get_integrator() const { return values.integrator; }
	void set_solver(int p_v);
	int get_solver() const { return values.solver; }
	void set_iterations(int p_v);
	int get_iterations() const { return values.iterations; }
	void set_tolerance(double p_v);
	double get_tolerance() const { return values.tolerance; }
	void set_cone(int p_v);
	int get_cone() const { return values.cone; }
	void set_impratio(double p_v);
	double get_impratio() const { return values.impratio; }
	void set_custom_gravity(bool p_v);
	bool get_custom_gravity() const { return values.custom_gravity; }
	void set_gravity(const Vector3 &p_v);
	Vector3 get_gravity() const { return values.gravity; }
	void set_step_mode(int p_v);
	int get_step_mode() const { return values.step_mode; }
	void set_paused(bool p_v);
	bool get_paused() const { return values.paused; }
	void set_arena_size(int64_t p_v);
	int64_t get_arena_size() const { return values.arena_size; }
	void set_share_static_geometry(bool p_v);
	bool get_share_static_geometry() const { return values.share_static_geometry; }
	void set_share_layers(int64_t p_v);
	int64_t get_share_layers() const { return values.share_layers; }
	void set_share_radius(double p_v);
	double get_share_radius() const { return values.share_radius; }
	void set_mirror_pool(const Dictionary &p_v);
	Dictionary get_mirror_pool() const { return values.mirror_pool; }
	void set_background_recompile(bool p_v);
	bool get_background_recompile() const { return values.background_recompile; }
	void set_adoptable_layers(int64_t p_v);
	int64_t get_adoptable_layers() const { return values.adoptable_layers; }
	void set_adoption_pool(const Dictionary &p_v);
	Dictionary get_adoption_pool() const { return values.adoption_pool; }
	void set_release_speed(double p_v);
	double get_release_speed() const { return values.release_speed; }
	void set_release_ticks(int64_t p_v);
	int64_t get_release_ticks() const { return values.release_ticks; }
	void set_threaded(bool p_v);
	bool get_threaded() const { return values.threaded; }
	void set_coupling(int p_v);
	int get_coupling() const { return values.coupling; }
	void set_coupling_pool(const Dictionary &p_v);
	Dictionary get_coupling_pool() const { return values.coupling_pool; }
	bool adopt(Node *p_body);
	Ref<MujocoEquality> add_weld(const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b);
	Ref<MujocoEquality> add_connect(const Ref<MujocoBody> &p_a, const Ref<MujocoBody> &p_b);
	void remove_equality(const Ref<MujocoEquality> &p_equality);
	void release(Node *p_body);
	Array get_adopted_bodies() const;
	Dictionary get_last_handover() const;
	void set_mirror_layers(int64_t p_v);
	int64_t get_mirror_layers() const { return values.mirror_layers; }
	Array get_contact_pairs() const;
	Dictionary cast_ray(const Vector3 &p_from, const Vector3 &p_to, bool p_include_static = true, const Ref<MujocoBody> &p_exclude = Ref<MujocoBody>(), int p_groups = 0x3f);
	void set_proxies(bool p_v);
	bool get_proxies() const { return values.proxies; }
	void set_options_source(const NodePath &p_path);
	NodePath get_options_source() const { return options_source; }

	void set_debug_draw(int p_flags);
	int get_debug_draw() const { return debug_draw; }
	MeshInstance3D *_debug_mesh_instance(bool p_create);
	void step(int p_substeps = -1);
	double get_sim_time() const;
	Dictionary get_stats() const;
	Error save_mjcf(const String &p_path);
	PackedByteArray save_state();
	Error load_state(const PackedByteArray &p_state);
	void reset();
	bool is_halted() const;
	String get_last_simulation_error() const;
	int64_t get_warning_count(Warning p_warning) const;
	PackedStringArray _get_configuration_warnings() const override;
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoWorld::Integrator);
VARIANT_ENUM_CAST(godot_mujoco::MujocoWorld::Solver);
VARIANT_ENUM_CAST(godot_mujoco::MujocoWorld::Cone);
VARIANT_ENUM_CAST(godot_mujoco::MujocoWorld::StepMode);
VARIANT_ENUM_CAST(godot_mujoco::MujocoWorld::Warning);
VARIANT_BITFIELD_CAST(godot_mujoco::MujocoWorld::DebugDraw);
