// Inspector for MujocoModel3D (SPEC §9.1): model summary, body tree, "Reimport model" and
// "Save as MJCF". Element values are edited through the override and pose/control properties.
#pragma once

#include "mujoco_model.h"

#include <godot_cpp/classes/editor_file_dialog.hpp>
#include <godot_cpp/classes/editor_inspector_plugin.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoInspectorPlugin : public EditorInspectorPlugin {
	GDCLASS(MujocoInspectorPlugin, EditorInspectorPlugin)

	EditorFileDialog *save_dialog = nullptr;
	Ref<MujocoModel> saving;

	void _reimport(const Ref<MujocoModel> &p_model);
	void _save_as(const Ref<MujocoModel> &p_model);
	void _save_path_selected(const String &p_path);

protected:
	static void _bind_methods() {}

public:
	bool _can_handle(Object *p_object) const override;
	void _parse_begin(Object *p_object) override;
	~MujocoInspectorPlugin();
};

} // namespace godot_mujoco
