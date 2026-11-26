// Editor viewport tools (SPEC §9.4): dropping model files into the 3D viewport, joint gizmos and
// the highlight of the body selected in the inspector. Editor only.
#pragma once

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo_plugin.hpp>
#include <godot_cpp/classes/editor_plugin.hpp>
#include <godot_cpp/classes/sub_viewport.hpp>
#include <godot_cpp/classes/sub_viewport_container.hpp>

namespace godot_mujoco {

using namespace godot;

// A transparent Control over a 3D editor viewport's surface. It ignores the mouse except while a
// drag of MuJoCo model files is in progress; then it takes the drop and creates a MujocoModel3D
// where the files were dropped, as the viewport does for scenes (D75).
class MujocoViewportDrop : public Control {
	GDCLASS(MujocoViewportDrop, Control)

	SubViewport *viewport = nullptr;
	SubViewportContainer *container = nullptr; // for its stretch shrink
	EditorPlugin *plugin = nullptr;

	static bool _model_files(const Variant &p_data, PackedStringArray &r_files);
	Vector3 _drop_position(const Vector2 &p_point) const;

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(SubViewport *p_viewport, SubViewportContainer *p_container, EditorPlugin *p_plugin);
	bool _can_drop_data(const Vector2 &p_at_position, const Variant &p_data) const override;
	void _drop_data(const Vector2 &p_at_position, const Variant &p_data) override;
};

class MujocoModel3D;
class MujocoInspectorPlugin;

// Gizmo of a selected MujocoModel3D (D76): a handle per named hinge and slide joint, dragged to pose
// the joint (it writes initial_joint_positions, as the pose/<joint> properties do, undoably), with
// the joint's axis, travel and limits. Also draws the body and joint highlighted from the
// inspector's body tree or by clicking a body in the viewport, even when the node isn't selected.
class MujocoJointGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(MujocoJointGizmoPlugin, EditorNode3DGizmoPlugin)

public:
	struct JointGeom {
		int world = -1;
		int ref_body = -1;
		int type = 0;
		String name;
		Vector3 anchor, axis, u; // world frame; u: the hinge handle's direction, turning with the joint
		double q = 0, qpos0 = 0, r = 0.1;
		bool limited = false;
		double lo = 0, hi = 0;
		Vector3 handle;
	};

private:
	EditorPlugin *plugin = nullptr;
	MujocoInspectorPlugin *inspector = nullptr;
	bool materials_made = false;
	Ref<StandardMaterial3D> tint; // the highlighted body, over its visual meshes
	ObjectID hl_node;
	int hl_body = -1; // reference model ids
	int hl_joint = -1;
	struct Drag {
		int joint = -1;
		bool started = false;
		double q0 = 0, accum = 0, last_raw = 0, s0 = 0;
		Vector3 ref_dir; // hinges: the in-plane direction angles are measured from
		Dictionary before;
	} drag;

	void _ensure_materials();
	static MujocoModel3D *_model(const Ref<EditorNode3DGizmo> &p_gizmo);
	void _apply(MujocoModel3D *p_node, const String &p_joint, double p_q);

protected:
	static void _bind_methods();

public:
	static MujocoJointGizmoPlugin *singleton;
	// Joint name -> handle position (global), and the current highlight: for tests and tools.
	Dictionary get_handle_points(Node3D *p_node) const;
	Vector2i get_highlight(Node3D *p_node) const;
	MujocoJointGizmoPlugin();
	~MujocoJointGizmoPlugin();
	void setup(EditorPlugin *p_plugin, MujocoInspectorPlugin *p_inspector) {
		plugin = p_plugin;
		inspector = p_inspector;
	}

	// Joints with handles: named hinges and slides, not those of flex vertices. Ids are reference ids.
	static bool joint_geom(MujocoModel3D *p_node, int p_ref_joint, JointGeom &r_geom);
	static bool is_selected(MujocoModel3D *p_node);
	void set_highlight(MujocoModel3D *p_node, int p_ref_body, int p_ref_joint);
	int get_highlight_body(const MujocoModel3D *p_node) const;
	int get_highlight_joint(const MujocoModel3D *p_node) const;
	// A body of p_node under the screen point (MuJoCo's ray against its geoms), or -1.
	static int body_at(MujocoModel3D *p_node, Camera3D *p_camera, const Vector2 &p_point);
	// Whether the screen point is on one of p_node's joint handles.
	static bool over_handle(MujocoModel3D *p_node, Camera3D *p_camera, const Vector2 &p_point);

	bool _has_gizmo(Node3D *p_node) const override;
	String _get_gizmo_name() const override { return "MujocoModel3D joints"; }
	int32_t _get_priority() const override { return -1; }
	void _redraw(const Ref<EditorNode3DGizmo> &p_gizmo) override;
	String _get_handle_name(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) const override;
	Variant _get_handle_value(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) const override;
	void _begin_handle_action(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) override;
	void _set_handle(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary, Camera3D *p_camera, const Vector2 &p_point) override;
	void _commit_handle(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary, const Variant &p_restore, bool p_cancel) override;
};

} // namespace godot_mujoco
