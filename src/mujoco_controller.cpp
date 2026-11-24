#include "mujoco_controller.h"

#include "mujoco_model_3d.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

void MujocoController::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			instance = Object::cast_to<MujocoModel3D>(get_parent());
			if (instance && instance->get_world_state()) {
				world_id = instance->get_world_state()->world_id;
				instance->get_world_state()->add_controller(this);
			}
		} break;
		case NOTIFICATION_EXIT_TREE: {
			if (MujocoServer *s = MujocoServer::get_singleton()) {
				if (MujocoWorldState *w = s->get_world(world_id, false)) {
					w->remove_controller(this);
				}
			}
			instance = nullptr;
			world_id = 0;
		} break;
	}
}

void MujocoController::_run_substep(double p_dt) {
	if (instance) {
		GDVIRTUAL_CALL(_substep, instance, p_dt);
	}
}

PackedStringArray MujocoController::_get_configuration_warnings() const {
	PackedStringArray w;
	if (!Object::cast_to<MujocoModel3D>(get_parent())) {
		w.push_back("MujocoController must be a child of a MujocoModel3D.");
	}
	return w;
}

void MujocoController::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_thread_safe", "safe"), &MujocoController::set_thread_safe);
	ClassDB::bind_method(D_METHOD("get_thread_safe"), &MujocoController::get_thread_safe);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "thread_safe"), "set_thread_safe", "get_thread_safe");
	GDVIRTUAL_BIND(_substep, "model", "dt");
}

} // namespace godot_mujoco
