// MujocoWorld: optional node giving access to the World3D's MuJoCo world (SPEC §5.5).
// M1 provides its read-only methods and signals; the settings properties come in M2.
#pragma once

#include <godot_cpp/classes/node.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoWorldState;

class MujocoWorld : public Node {
	GDCLASS(MujocoWorld, Node)

	uint64_t registered_world = 0; // World3D instance id
	bool duplicate = false;

	MujocoWorldState *_state() const;

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	double get_sim_time() const;
	Dictionary get_stats() const;
	Error save_mjcf(const String &p_path);
	void reset();
	PackedStringArray _get_configuration_warnings() const override;
};

} // namespace godot_mujoco
