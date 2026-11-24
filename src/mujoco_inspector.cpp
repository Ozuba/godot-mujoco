#include "mujoco_inspector.h"

#include "mj_util.h"
#include "mujoco_model_3d.h"

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/editor_file_system.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/tree.hpp>
#include <godot_cpp/classes/tree_item.hpp>
#include <godot_cpp/classes/v_box_container.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <vector>

namespace godot_mujoco {

MujocoInspectorPlugin::~MujocoInspectorPlugin() {
	if (save_dialog) {
		save_dialog->queue_free();
	}
}

bool MujocoInspectorPlugin::_can_handle(Object *p_object) const {
	return Object::cast_to<MujocoModel3D>(p_object) != nullptr;
}

static String joint_type_name(int t) {
	switch (t) {
		case mjJNT_FREE:
			return "free";
		case mjJNT_BALL:
			return "ball";
		case mjJNT_SLIDE:
			return "slide";
		default:
			return "hinge";
	}
}

void MujocoInspectorPlugin::_parse_begin(Object *p_object) {
	MujocoModel3D *inst = Object::cast_to<MujocoModel3D>(p_object);
	Ref<MujocoModel> model = inst ? inst->get_model() : Ref<MujocoModel>();
	if (model.is_null()) {
		return;
	}
	VBoxContainer *box = memnew(VBoxContainer);
	const mjModel *ref = model->get_reference_model();
	Label *summary = memnew(Label);
	summary->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	if (ref) {
		summary->set_text(vformat("%d bodies, %d joints (%d dofs), %d actuators, %d sensors, %d geoms, %d meshes",
				(int64_t)ref->nbody - 1, (int64_t)ref->njnt, (int64_t)ref->nv, (int64_t)ref->nu, (int64_t)ref->nsensor, (int64_t)ref->ngeom, (int64_t)ref->nmesh));
	} else {
		summary->set_text("Model error: " + model->get_reference_error());
	}
	box->add_child(summary);

	HBoxContainer *buttons = memnew(HBoxContainer);
	Button *reimport = memnew(Button);
	reimport->set_text("Reimport model");
	reimport->set_tooltip_text("Reimport the model's source file, to pick up changes to included files and meshes (SPEC 5.1.1).");
	reimport->set_disabled(!model->get_path().begins_with("res://") || model->get_path().contains("::"));
	reimport->connect("pressed", callable_mp(this, &MujocoInspectorPlugin::_reimport).bind(model));
	buttons->add_child(reimport);
	Button *save = memnew(Button);
	save->set_text("Save as MJCF...");
	save->set_tooltip_text("Write the model's spec to a new MJCF file (with its meshes and textures), which is then imported like any model.");
	save->connect("pressed", callable_mp(this, &MujocoInspectorPlugin::_save_as).bind(model));
	buttons->add_child(save);
	box->add_child(buttons);

	if (ref) {
		// Body tree with each body's joints.
		Tree *tree = memnew(Tree);
		tree->set_custom_minimum_size(Vector2(0, 220));
		tree->set_hide_root(true);
		TreeItem *root = tree->create_item();
		std::vector<TreeItem *> items(ref->nbody, nullptr);
		items[0] = root;
		for (int b = 1; b < ref->nbody; b++) {
			TreeItem *parent = items[ref->body_parentid[b]] ? items[ref->body_parentid[b]] : root;
			TreeItem *it = tree->create_item(parent);
			String name = mj_name(ref, mjOBJ_BODY, b);
			it->set_text(0, name.begins_with("__") ? String("(unnamed)") : name);
			items[b] = it;
			for (int j = ref->body_jntadr[b]; j >= 0 && j < ref->body_jntadr[b] + ref->body_jntnum[b]; j++) {
				TreeItem *ji = tree->create_item(it);
				String jn = mj_name(ref, mjOBJ_JOINT, j);
				ji->set_text(0, vformat("%s (%s joint)", jn.begins_with("__") ? String("unnamed") : jn, joint_type_name(ref->jnt_type[j])));
				ji->set_custom_color(0, Color(0.7, 0.85, 1.0));
			}
		}
		box->add_child(tree);
	}
	add_custom_control(box);
}

void MujocoInspectorPlugin::_reimport(const Ref<MujocoModel> &p_model) {
	PackedStringArray files;
	files.push_back(p_model->get_path());
	EditorInterface::get_singleton()->get_resource_filesystem()->reimport_files(files);
}

void MujocoInspectorPlugin::_save_as(const Ref<MujocoModel> &p_model) {
	saving = p_model;
	if (!save_dialog) {
		save_dialog = memnew(EditorFileDialog);
		save_dialog->set_file_mode(EditorFileDialog::FILE_MODE_SAVE_FILE);
		save_dialog->add_filter("*.mjcf", "MuJoCo model");
		save_dialog->connect("file_selected", callable_mp(this, &MujocoInspectorPlugin::_save_path_selected));
		EditorInterface::get_singleton()->get_base_control()->add_child(save_dialog);
	}
	save_dialog->popup_file_dialog();
}

void MujocoInspectorPlugin::_save_path_selected(const String &p_path) {
	if (saving.is_valid() && saving->save_mjcf(p_path) == OK) {
		EditorInterface::get_singleton()->get_resource_filesystem()->scan();
	}
}

} // namespace godot_mujoco
