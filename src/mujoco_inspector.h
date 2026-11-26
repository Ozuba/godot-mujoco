// Inspector for MujocoModel3D (SPEC §9.1): model summary, body tree, "Reimport model" and
// "Save as MJCF". Element values are edited through the override and pose/control properties.
#pragma once

#include "mujoco_model.h"

#include <godot_cpp/classes/editor_file_dialog.hpp>
#include <godot_cpp/classes/editor_inspector_plugin.hpp>
#include <godot_cpp/classes/tree_item.hpp>
#include <godot_cpp/templates/hash_map.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoModel3D;
class MujocoJointGizmoPlugin;

class MujocoInspectorPlugin : public EditorInspectorPlugin {
	GDCLASS(MujocoInspectorPlugin, EditorInspectorPlugin)

	EditorFileDialog *save_dialog = nullptr;
	Ref<MujocoModel> saving;
	MujocoJointGizmoPlugin *gizmo = nullptr;
	// The body tree shown last, and its rows by (kind << 32 | reference id); kind 0 body, 1 joint.
	ObjectID tree_id, tree_node;
	HashMap<int64_t, TreeItem *> tree_items;

	void _tree_selected();

	void _reimport(const Ref<MujocoModel> &p_model);
	void _save_as(const Ref<MujocoModel> &p_model);
	void _save_path_selected(const String &p_path);

protected:
	static void _bind_methods() {}

public:
	bool _can_handle(Object *p_object) const override;
	void _parse_begin(Object *p_object) override;
	~MujocoInspectorPlugin();
	void set_gizmo(MujocoJointGizmoPlugin *p_gizmo) { gizmo = p_gizmo; }
	// Selects a joint's row (p_ref_joint >= 0) or a body's row in the body tree shown for p_node.
	void select_in_tree(MujocoModel3D *p_node, int p_ref_body, int p_ref_joint);
};

} // namespace godot_mujoco
