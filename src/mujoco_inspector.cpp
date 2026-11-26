#include "mujoco_inspector.h"

#include "mj_util.h"
#include "mujoco_editor_tools.h"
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
		tree->set_tooltip_text("Select a body or joint to highlight it in the 3D viewport. Drag a joint's handle there to pose it; click a body there to find it here.");
		tree_items.clear();
		tree_id = ObjectID(tree->get_instance_id());
		tree_node = ObjectID(inst->get_instance_id());
		tree->connect("item_selected", callable_mp(this, &MujocoInspectorPlugin::_tree_selected));
		TreeItem *root = tree->create_item();
		std::vector<TreeItem *> items(ref->nbody, nullptr);
		items[0] = root;
		for (int b = 1; b < ref->nbody; b++) {
			TreeItem *parent = items[ref->body_parentid[b]] ? items[ref->body_parentid[b]] : root;
			TreeItem *it = tree->create_item(parent);
			String name = mj_name(ref, mjOBJ_BODY, b);
			it->set_text(0, name.begins_with("__") ? String("(unnamed)") : name);
			it->set_metadata(0, Vector2i(0, b));
			tree_items[b] = it;
			items[b] = it;
			for (int j = ref->body_jntadr[b]; j >= 0 && j < ref->body_jntadr[b] + ref->body_jntnum[b]; j++) {
				TreeItem *ji = tree->create_item(it);
				String jn = mj_name(ref, mjOBJ_JOINT, j);
				ji->set_text(0, vformat("%s (%s joint)", jn.begins_with("__") ? String("unnamed") : jn, joint_type_name(ref->jnt_type[j])));
				ji->set_custom_color(0, Color(0.7, 0.85, 1.0));
				ji->set_metadata(0, Vector2i(1, j));
				tree_items[((int64_t)1 << 32) | j] = ji;
			}
		}
		box->add_child(tree);
		// The rebuilt tree shows the current highlight (the inspector rebuilds on property list changes).
		if (gizmo) {
			int hj = gizmo->get_highlight_joint(inst), hb = gizmo->get_highlight_body(inst);
			TreeItem **sel = tree_items.getptr(hj >= 0 ? (((int64_t)1 << 32) | hj) : (int64_t)hb);
			if ((hj >= 0 || hb >= 0) && sel) {
				(*sel)->select(0);
			} else {
				gizmo->set_highlight(nullptr, -1, -1); // another node: nothing highlighted yet
			}
		}
	}
	add_custom_control(box);
}

void MujocoInspectorPlugin::_tree_selected() {
	Tree *tree = Object::cast_to<Tree>(ObjectDB::get_instance(tree_id));
	MujocoModel3D *node = Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(tree_node));
	TreeItem *it = tree ? tree->get_selected() : nullptr;
	if (!it || !node || !gizmo || node->get_model().is_null()) {
		return;
	}
	Vector2i meta = it->get_metadata(0);
	const mjModel *ref = node->get_model()->get_reference_model();
	if (meta.x == 1) {
		gizmo->set_highlight(node, ref && meta.y < ref->njnt ? ref->jnt_bodyid[meta.y] : -1, meta.y);
	} else {
		gizmo->set_highlight(node, meta.y, -1);
	}
}

void MujocoInspectorPlugin::select_in_tree(MujocoModel3D *p_node, int p_ref_body, int p_ref_joint) {
	Tree *tree = Object::cast_to<Tree>(ObjectDB::get_instance(tree_id));
	if (!tree || !p_node || tree_node != ObjectID(p_node->get_instance_id())) {
		return;
	}
	TreeItem **it = tree_items.getptr(p_ref_joint >= 0 ? (((int64_t)1 << 32) | p_ref_joint) : (int64_t)p_ref_body);
	if (!it) {
		if (TreeItem *sel = tree->get_selected()) {
			sel->deselect(0);
		}
		return;
	}
	if (tree->get_selected() != *it) {
		(*it)->select(0);
	}
	tree->scroll_to_item(*it);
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
