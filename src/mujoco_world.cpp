#include "mujoco_world.h"

#include "mujoco_model_3d.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot_mujoco {

MujocoWorldState *MujocoWorld::_state() const {
	if (registered_world == 0 || duplicate) {
		return nullptr;
	}
	return MujocoServer::get_singleton()->get_world(registered_world, false);
}

void MujocoWorld::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			Viewport *vp = get_viewport();
			ERR_FAIL_NULL(vp);
			Ref<World3D> w = vp->find_world_3d();
			ERR_FAIL_COND(w.is_null());
			MujocoServer *server = MujocoServer::get_singleton();
			server->connect_tree(get_tree());
			registered_world = (uint64_t)w->get_instance_id();
			MujocoWorldState *state = server->get_world(registered_world, true);
					if (state->world_node && state->world_node != this) {
				duplicate = true;
				ERR_PRINT(vformat("A World3D can have at most one MujocoWorld; '%s' is ignored (SPEC section 5.5).", get_name()));
				update_configuration_warnings();
				return;
			}
			duplicate = false;
			state->world_node = this;
		} break;
		case NOTIFICATION_EXIT_TREE: {
			if (MujocoWorldState *state = _state()) {
				if (state->world_node == this) {
					state->world_node = nullptr;
				}
				MujocoServer::get_singleton()->release_world_if_empty(registered_world);
			}
			registered_world = 0;
			duplicate = false;
		} break;
	}
}

double MujocoWorld::get_sim_time() const {
	MujocoWorldState *s = _state();
	return s ? s->get_sim_time() : 0.0;
}

Dictionary MujocoWorld::get_stats() const {
	MujocoWorldState *s = _state();
	return s ? s->get_stats() : Dictionary();
}

Error MujocoWorld::save_mjcf(const String &p_path) {
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL_V(s, ERR_UNCONFIGURED);
	return s->save_mjcf(p_path);
}

void MujocoWorld::reset() {
	ERR_FAIL_COND_MSG(Engine::get_singleton()->is_editor_hint(), "MujocoWorld.reset() only runs at runtime.");
	MujocoWorldState *s = _state();
	ERR_FAIL_NULL(s);
	if (!s->ensure_compiled()) {
		return;
	}
	for (InstanceBinding &b : s->bindings) {
		if (b.node) {
			b.node->reset();
		}
	}
}

PackedStringArray MujocoWorld::_get_configuration_warnings() const {
	PackedStringArray w;
	if (duplicate) {
		w.push_back("Another MujocoWorld already exists in this World3D; this one is ignored.");
	}
	return w;
}

void MujocoWorld::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_sim_time"), &MujocoWorld::get_sim_time);
	ClassDB::bind_method(D_METHOD("get_stats"), &MujocoWorld::get_stats);
	ClassDB::bind_method(D_METHOD("save_mjcf", "path"), &MujocoWorld::save_mjcf);
	ClassDB::bind_method(D_METHOD("reset"), &MujocoWorld::reset);
	ADD_SIGNAL(MethodInfo("compiled"));
	ADD_SIGNAL(MethodInfo("compile_failed", PropertyInfo(Variant::STRING, "message")));
	ADD_SIGNAL(MethodInfo("stepped", PropertyInfo(Variant::FLOAT, "sim_time")));
}

} // namespace godot_mujoco
