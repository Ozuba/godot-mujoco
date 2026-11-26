// MJCF and URDF importers (SPEC §5.1, §5.1.1). Editor only.
#pragma once

#include "mujoco_model.h"

#include <godot_cpp/classes/editor_import_plugin.hpp>
#include <godot_cpp/classes/editor_plugin.hpp>
#include <godot_cpp/classes/editor_scene_post_import_plugin.hpp>
#include <godot_cpp/classes/editor_inspector_plugin.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo_plugin.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/node3d.hpp>

namespace godot_mujoco {

using namespace godot;

enum class SourceKind {
	MJCF,
	URDF,
};

// Builds a self-contained MujocoModel from a model file: pre-processed MJCF text plus every file
// it needs, read through mjVFS at runtime.
Error import_model_file(const String &p_source, SourceKind p_kind, const Dictionary &p_options, Ref<MujocoModel> &r_model, String &r_log);

// .xml handling (D77): the root element's name of an XML file, whether another MJCF file nearby
// includes a file, and setting the files found not to be models to Godot's "skip" importer once the
// import pass is over (called on EditorFileSystem.resources_reimported).
String xml_file_root(const String &p_path);
bool mjcf_is_included(const String &p_abs);
void apply_pending_import_skips();

class MujocoImportPluginBase : public EditorImportPlugin {
	GDCLASS(MujocoImportPluginBase, EditorImportPlugin)

protected:
	static void _bind_methods() {}
	virtual SourceKind kind() const { return SourceKind::MJCF; }

public:
	String _get_save_extension() const override { return "res"; }
	String _get_resource_type() const override { return "MujocoModel"; }
	int32_t _get_preset_count() const override { return 1; }
	String _get_preset_name(int32_t p_preset_index) const override { return "Default"; }
	float _get_priority() const override { return 1.0f; }
	// After Godot's scene importers (order 100), so Collada and glTF meshes can be loaded.
	int32_t _get_import_order() const override { return 200; }
	int32_t _get_format_version() const override { return 2; }
	bool _can_import_threaded() const override { return false; }
	TypedArray<Dictionary> _get_import_options(const String &p_path, int32_t p_preset_index) const override;
	bool _get_option_visibility(const String &p_path, const StringName &p_option_name, const Dictionary &p_options) const override { return true; }
	Error _import(const String &p_source_file, const String &p_save_path, const Dictionary &p_options,
			const TypedArray<String> &p_platform_variants, const TypedArray<String> &p_gen_files) const override;
};

class MujocoMJCFImportPlugin : public MujocoImportPluginBase {
	GDCLASS(MujocoMJCFImportPlugin, MujocoImportPluginBase)

protected:
	static void _bind_methods() {}
	SourceKind kind() const override { return SourceKind::MJCF; }

public:
	String _get_importer_name() const override { return "godot_mujoco.mjcf"; }
	String _get_visible_name() const override { return "MuJoCo Model (MJCF)"; }
	PackedStringArray _get_recognized_extensions() const override;
};

class MujocoURDFImportPlugin : public MujocoImportPluginBase {
	GDCLASS(MujocoURDFImportPlugin, MujocoImportPluginBase)

protected:
	static void _bind_methods() {}
	SourceKind kind() const override { return SourceKind::URDF; }

public:
	String _get_importer_name() const override { return "godot_mujoco.urdf"; }
	String _get_visible_name() const override { return "MuJoCo Model (URDF)"; }
	PackedStringArray _get_recognized_extensions() const override;
};

// The same model files imported as editable scenes (SPEC revision 5 #20): a MujocoModel3D root with
// visuals = NONE, one MujocoAttachment3D per body (nested like the bodies), and real MeshInstance3D
// visuals that can be restyled, relayered or replaced. Chosen per file with "Import As".
class MujocoSceneImportPluginBase : public MujocoImportPluginBase {
	GDCLASS(MujocoSceneImportPluginBase, MujocoImportPluginBase)

protected:
	static void _bind_methods() {}

public:
	String _get_save_extension() const override { return "scn"; }
	String _get_resource_type() const override { return "PackedScene"; }
	float _get_priority() const override { return 0.5f; } // the model resource stays the default
	Error _import(const String &p_source_file, const String &p_save_path, const Dictionary &p_options,
			const TypedArray<String> &p_platform_variants, const TypedArray<String> &p_gen_files) const override;
};

class MujocoMJCFSceneImportPlugin : public MujocoSceneImportPluginBase {
	GDCLASS(MujocoMJCFSceneImportPlugin, MujocoSceneImportPluginBase)

protected:
	static void _bind_methods() {}
	SourceKind kind() const override { return SourceKind::MJCF; }

public:
	String _get_importer_name() const override { return "godot_mujoco.mjcf_scene"; }
	String _get_visible_name() const override { return "MuJoCo Model as Scene (MJCF)"; }
	PackedStringArray _get_recognized_extensions() const override;
};

class MujocoURDFSceneImportPlugin : public MujocoSceneImportPluginBase {
	GDCLASS(MujocoURDFSceneImportPlugin, MujocoSceneImportPluginBase)

protected:
	static void _bind_methods() {}
	SourceKind kind() const override { return SourceKind::URDF; }

public:
	String _get_importer_name() const override { return "godot_mujoco.urdf_scene"; }
	String _get_visible_name() const override { return "MuJoCo Model as Scene (URDF)"; }
	PackedStringArray _get_recognized_extensions() const override;
};

class MujocoScenePostImportPlugin : public EditorScenePostImportPlugin {
	GDCLASS(MujocoScenePostImportPlugin, EditorScenePostImportPlugin)

protected:
	static void _bind_methods() {}

public:
	void _get_import_options(const String &p_path) override;
	void _post_process(Node *p_scene) override;
};

class MujocoEditorPlugin : public EditorPlugin {
	GDCLASS(MujocoEditorPlugin, EditorPlugin)

	Ref<MujocoMJCFImportPlugin> mjcf_importer;
	Ref<MujocoURDFImportPlugin> urdf_importer;
	Ref<EditorInspectorPlugin> inspector;
	Ref<MujocoMJCFSceneImportPlugin> mjcf_scene_importer;
	Ref<MujocoURDFSceneImportPlugin> urdf_scene_importer;
	Ref<MujocoScenePostImportPlugin> post_import;

protected:
	static void _bind_methods() {}
	void _notification(int p_what);
	void _decompose_selection();
	Vector<ObjectID> viewport_tools; // MujocoViewportDrop overlays (D75)
	void _attach_viewport_tools();
	void _detach_viewport_tools();
	Ref<EditorNode3DGizmoPlugin> joint_gizmo; // MujocoJointGizmoPlugin (D76)
	ObjectID edited_model;
	Vector<ObjectID> selected_models; // their gizmos draw only while selected
	void _selection_changed();
	void _resources_reimported(const PackedStringArray &p_files);
	void _catch_up_imports();
	bool catch_up_scanned = false;

public:
	String _get_plugin_name() const override { return "godot_mujoco"; }
	bool _handles(Object *p_object) const override;
	void _edit(Object *p_object) override;
	int32_t _forward_3d_gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) override;
};

} // namespace godot_mujoco
