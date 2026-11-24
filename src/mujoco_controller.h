// MujocoController: per-substep control (SPEC §5.7). Called from MuJoCo's control callback
// (mjcb_control) inside each mj_step, after positions and velocities, before actuation.
#pragma once

#include "mujoco_model_3d.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/core/gdvirtual.gen.inc>

namespace godot_mujoco {

using namespace godot;

class MujocoController : public Node {
	GDCLASS(MujocoController, Node)

	bool thread_safe = false;
	MujocoModel3D *instance = nullptr;
	uint64_t world_id = 0;

protected:
	static void _bind_methods();
	void _notification(int p_what);

	GDVIRTUAL2(_substep, MujocoModel3D *, double)

public:
	void set_thread_safe(bool p_safe) { thread_safe = p_safe; }
	bool get_thread_safe() const { return thread_safe; }
	MujocoModel3D *get_instance() const { return instance; }
	PackedStringArray _get_configuration_warnings() const override;

	// Internal: run one substep.
	void _run_substep(double p_dt);
};

} // namespace godot_mujoco
