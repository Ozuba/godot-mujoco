// Editor-only registration: import plugins (SPEC §5.1).
#include "mujoco_editor_tools.h"
#include "mujoco_importer.h"
#include "mujoco_inspector.h"

#include <godot_cpp/classes/editor_plugin_registration.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

void register_editor_types() {
	GDREGISTER_INTERNAL_CLASS(MujocoImportPluginBase);
	GDREGISTER_INTERNAL_CLASS(MujocoMJCFImportPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoURDFImportPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoSceneImportPluginBase);
	GDREGISTER_INTERNAL_CLASS(MujocoScenePostImportPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoMJCFSceneImportPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoURDFSceneImportPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoInspectorPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoViewportDrop);
	GDREGISTER_INTERNAL_CLASS(MujocoJointGizmoPlugin);
	GDREGISTER_INTERNAL_CLASS(MujocoEditorPlugin);
	EditorPlugins::add_by_type<MujocoEditorPlugin>();
}

void unregister_editor_types() {
	EditorPlugins::remove_by_type<MujocoEditorPlugin>();
}

} // namespace godot_mujoco
