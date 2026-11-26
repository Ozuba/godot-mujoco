#include "mujoco_editor_tools.h"

#include "mj_util.h"
#include "mujoco_inspector.h"
#include "mujoco_model.h"
#include "mujoco_model_3d.h"
#include "mujoco_visuals.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/editor_file_system.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/triangle_mesh.hpp>
#include <godot_cpp/classes/editor_selection.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

void MujocoViewportDrop::setup(SubViewport *p_viewport, SubViewportContainer *p_container, EditorPlugin *p_plugin) {
	viewport = p_viewport;
	container = p_container;
	plugin = p_plugin;
	set_name("MujocoViewportDrop");
	set_anchors_and_offsets_preset(PRESET_FULL_RECT);
	set_mouse_filter(MOUSE_FILTER_IGNORE);
}

bool MujocoViewportDrop::_model_files(const Variant &p_data, PackedStringArray &r_files) {
	if (p_data.get_type() != Variant::DICTIONARY) {
		return false;
	}
	Dictionary d = p_data;
	if (String(d.get("type", "")) != "files") {
		return false;
	}
	PackedStringArray files = d.get("files", PackedStringArray());
	EditorFileSystem *fs = EditorInterface::get_singleton()->get_resource_filesystem();
	for (const String &f : files) {
		if (fs->get_file_type(f) != "MujocoModel") {
			return false; // scenes, meshes and mixed drags stay with the viewport
		}
		r_files.push_back(f);
	}
	return !r_files.is_empty();
}

void MujocoViewportDrop::_notification(int p_what) {
	if (p_what == NOTIFICATION_DRAG_BEGIN) {
		PackedStringArray files;
		if (_model_files(get_viewport()->gui_get_drag_data(), files)) {
			set_mouse_filter(MOUSE_FILTER_STOP);
		}
	} else if (p_what == NOTIFICATION_DRAG_END) {
		set_mouse_filter(MOUSE_FILTER_IGNORE);
	}
}

bool MujocoViewportDrop::_can_drop_data(const Vector2 &p_at_position, const Variant &p_data) const {
	PackedStringArray files;
	return _model_files(p_data, files);
}

// On the surface under the drop point (a physics ray against the edited scene's collision shapes),
// else on the ground plane y = 0 within 50 m, else 5 m in front of the camera. As the viewport
// places dropped scenes, without its bounding-box offset: model origins are usually at their base.
Vector3 MujocoViewportDrop::_drop_position(const Vector2 &p_point) const {
	Camera3D *cam = viewport ? viewport->get_camera_3d() : nullptr;
	if (!cam) {
		return Vector3();
	}
	Vector2 p = p_point / (container ? (real_t)MAX(container->get_stretch_shrink(), 1) : (real_t)1);
	Vector3 from = cam->project_ray_origin(p);
	Vector3 dir = cam->project_ray_normal(p);
	Ref<World3D> world = viewport->get_world_3d();
	if (world.is_valid() && world->get_direct_space_state()) {
		Ref<PhysicsRayQueryParameters3D> q = PhysicsRayQueryParameters3D::create(from, from + dir * cam->get_far());
		Dictionary hit = world->get_direct_space_state()->intersect_ray(q);
		if (!hit.is_empty()) {
			return hit["position"];
		}
	}
	if (dir.y < -1e-4) {
		real_t t = -from.y / dir.y;
		if (t > 0 && t < 50) {
			return from + dir * t;
		}
	}
	return from + dir * 5.0;
}

void MujocoViewportDrop::_drop_data(const Vector2 &p_at_position, const Variant &p_data) {
	set_mouse_filter(MOUSE_FILTER_IGNORE);
	PackedStringArray files;
	if (!_model_files(p_data, files) || !plugin) {
		return;
	}
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *root = ei->get_edited_scene_root();
	if (!root) {
		WARN_PRINT("MuJoCo: open or create a 3D scene before dropping a model into the viewport.");
		return;
	}
	// The parent as the viewport chooses it: the selected node's parent; Shift: the selected node;
	// Alt: the scene root.
	Node *parent = root;
	TypedArray<Node> selected = ei->get_selection()->get_top_selected_nodes();
	if (!selected.is_empty() && !Input::get_singleton()->is_key_pressed(KEY_ALT)) {
		Node *sel = Object::cast_to<Node>(selected[0]);
		if (Input::get_singleton()->is_key_pressed(KEY_SHIFT)) {
			parent = sel;
		} else if (sel && sel != root) {
			parent = sel->get_parent();
		}
	}
	if (!parent) {
		parent = root;
	}
	Node3D *parent3d = Object::cast_to<Node3D>(parent);
	Vector3 pos = _drop_position(p_at_position);

	EditorUndoRedoManager *ur = plugin->get_undo_redo();
	ur->create_action("Create MujocoModel3D", UndoRedo::MERGE_DISABLE, root);
	ur->add_do_method(ei->get_selection(), "clear");
	for (int i = 0; i < files.size(); i++) {
		Ref<MujocoModel> model = ResourceLoader::get_singleton()->load(files[i]);
		if (model.is_null()) {
			continue;
		}
		MujocoModel3D *node = memnew(MujocoModel3D);
		// Menagerie's entry files are all scene.xml: name those after their folder.
		String base = files[i].get_file().get_basename();
		if (base.to_lower() == "scene" || base.to_lower() == "model") {
			base = files[i].get_base_dir().get_file();
		}
		node->set_name(base.to_pascal_case());
		node->set_model(model);
		node->set_up_axis(model->get_default_up_axis());
		// Several files: side by side along the camera's right, a model extent apart.
		Vector3 at = pos;
		if (i > 0 && viewport && viewport->get_camera_3d()) {
			const mjModel *ref = model->get_reference_model();
			real_t step = ref ? (real_t)MAX(ref->stat.extent, 0.5) * 2 : (real_t)1;
			at += viewport->get_camera_3d()->get_global_transform().basis.get_column(0) * step * i;
		}
		Transform3D xf(Basis(), at);
		node->set_transform(parent3d && parent3d->is_inside_tree() ? parent3d->get_global_transform().affine_inverse() * xf : xf);
		ur->add_do_method(parent, "add_child", node, true);
		ur->add_do_method(node, "set_owner", root);
		ur->add_do_method(ei->get_selection(), "add_node", node);
		ur->add_do_reference(node);
		ur->add_undo_method(parent, "remove_child", node);
	}
	ur->commit_action();
}

// ---------------------------------------------------------------------------------------------
// Joint gizmo (D76)

MujocoJointGizmoPlugin *MujocoJointGizmoPlugin::singleton = nullptr;

void MujocoJointGizmoPlugin::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_handle_points", "node"), &MujocoJointGizmoPlugin::get_handle_points);
	ClassDB::bind_method(D_METHOD("get_highlight", "node"), &MujocoJointGizmoPlugin::get_highlight);
}

Dictionary MujocoJointGizmoPlugin::get_handle_points(Node3D *p_node) const {
	Dictionary out;
	MujocoModel3D *node = Object::cast_to<MujocoModel3D>(p_node);
	MujocoWorldState *ws = node ? node->get_world_state() : nullptr;
	InstanceBinding *b = ws ? ws->binding_for(node) : nullptr;
	for (int rj = 0; b && rj < (int)b->joint.size(); rj++) {
		JointGeom g;
		if (joint_geom(node, rj, g)) {
			out[g.name] = g.handle;
		}
	}
	return out;
}

Vector2i MujocoJointGizmoPlugin::get_highlight(Node3D *p_node) const {
	MujocoModel3D *node = Object::cast_to<MujocoModel3D>(p_node);
	return Vector2i(get_highlight_body(node), get_highlight_joint(node));
}

MujocoJointGizmoPlugin::MujocoJointGizmoPlugin() {
	singleton = this;
}

MujocoJointGizmoPlugin::~MujocoJointGizmoPlugin() {
	if (singleton == this) {
		singleton = nullptr;
	}
}

void MujocoJointGizmoPlugin::_ensure_materials() {
	if (materials_made) {
		return;
	}
	materials_made = true;
	create_material("joint", Color(0.35, 0.8, 1.0), false, true);
	create_material("joint_highlight", Color(1.0, 0.8, 0.2), false, true);
	create_material("body_highlight", Color(1.0, 0.55, 0.1), false, true);
	create_handle_material("handles");
	tint.instantiate();
	tint->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
	tint->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	tint->set_albedo(Color(1.0, 0.55, 0.1, 0.45));
	tint->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, true);
	tint->set_flag(BaseMaterial3D::FLAG_DISABLE_FOG, true);
	tint->set_cull_mode(BaseMaterial3D::CULL_BACK);
	tint->set_render_priority(Material::RENDER_PRIORITY_MAX);
}

bool MujocoJointGizmoPlugin::_has_gizmo(Node3D *p_node) const {
	return Object::cast_to<MujocoModel3D>(p_node) != nullptr;
}

MujocoModel3D *MujocoJointGizmoPlugin::_model(const Ref<EditorNode3DGizmo> &p_gizmo) {
	return p_gizmo.is_valid() ? Object::cast_to<MujocoModel3D>(p_gizmo->get_node_3d()) : nullptr;
}

bool MujocoJointGizmoPlugin::is_selected(MujocoModel3D *p_node) {
	return EditorInterface::get_singleton()->get_selection()->get_selected_nodes().has(p_node);
}

bool MujocoJointGizmoPlugin::joint_geom(MujocoModel3D *p_node, int p_ref_joint, JointGeom &r) {
	MujocoWorldState *ws = p_node ? p_node->get_world_state() : nullptr;
	InstanceBinding *b = ws ? ws->binding_for(p_node) : nullptr;
	if (!b || !ws->m || !ws->d || p_ref_joint < 0 || p_ref_joint >= (int)b->joint.size()) {
		return false;
	}
	const mjModel *m = ws->m;
	const mjData *d = ws->d;
	int j = b->joint[p_ref_joint];
	if (j < 0 || (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE)) {
		return false;
	}
	r.name = mj_name(b->ref, mjOBJ_JOINT, p_ref_joint);
	if (r.name.is_empty()) {
		return false; // pose/<joint> needs a name
	}
	int body = m->jnt_bodyid[j];
	for (int f = 0; f < m->nflex; f++) {
		for (int v = 0; v < m->flex_vertnum[f]; v++) {
			if (m->flex_vertbodyid[m->flex_vertadr[f] + v] == body) {
				return false; // cloth and soft body vertices: hundreds of slides
			}
		}
		for (int n = 0; n < m->flex_nodenum[f]; n++) {
			if (m->flex_nodebodyid[m->flex_nodeadr[f] + n] == body) {
				return false;
			}
		}
	}
	r.world = j;
	r.ref_body = b->ref->jnt_bodyid[p_ref_joint];
	r.type = m->jnt_type[j];
	r.anchor = vec_from_mj(d->xanchor + 3 * j);
	r.axis = vec_from_mj(d->xaxis + 3 * j).normalized();
	int adr = m->jnt_qposadr[j];
	r.q = d->qpos[adr];
	r.qpos0 = m->qpos0[adr];
	r.limited = m->jnt_limited[j];
	r.lo = m->jnt_range[2 * j];
	r.hi = m->jnt_range[2 * j + 1];
	r.r = CLAMP(b->ref->stat.extent * 0.1, 0.03, 0.4);
	if (r.type == mjJNT_HINGE) {
		Vector3 la = vec_from_mj(m->jnt_axis + 3 * j).normalized();
		Vector3 perp = la.cross(Math::abs(la.x) < 0.9 ? Vector3(1, 0, 0) : Vector3(0, 1, 0)).normalized();
		r.u = basis_from_mat(d->xmat + 9 * body).xform(perp).normalized();
		r.handle = r.anchor + r.u * r.r;
	} else {
		// xanchor is where the slide starts (before its own displacement); the handle moves with it.
		r.handle = r.anchor + r.axis * (r.q - r.qpos0);
	}
	return true;
}

void MujocoJointGizmoPlugin::_redraw(const Ref<EditorNode3DGizmo> &p_gizmo) {
	p_gizmo->clear();
	MujocoModel3D *node = _model(p_gizmo);
	MujocoWorldState *ws = node ? node->get_world_state() : nullptr;
	InstanceBinding *b = ws ? ws->binding_for(node) : nullptr;
	if (!b || !ws->m || !ws->d) {
		return;
	}
	Transform3D inv = node->get_global_transform().affine_inverse();
	// Picking: the generated visuals are internal nodes without gizmos, so the viewport selects the
	// node by these boxes, one per geom (its oriented bounding box). Rebuilt with the pose.
	{
		const mjModel *m = ws->m;
		const mjData *d = ws->d;
		PackedVector3Array faces;
		static const int quads[6][4] = { { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 }, { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
		for (int g : b->geom) {
			if (g < 0 || m->geom_type[g] == mjGEOM_PLANE || m->geom_rgba[4 * g + 3] == 0) {
				continue;
			}
			Transform3D t = inv * xform_from_mat(d->geom_xpos + 3 * g, d->geom_xmat + 9 * g);
			const mjtNum *a = m->geom_aabb + 6 * g;
			Vector3 v[8];
			for (int k = 0; k < 8; k++) {
				v[k] = t.xform(Vector3(a[0] + (k & 1 ? a[3] : -a[3]), a[1] + (k & 2 ? a[4] : -a[4]), a[2] + (k & 4 ? a[5] : -a[5])));
			}
			for (const auto &q : quads) {
				faces.push_back(v[q[0]]);
				faces.push_back(v[q[1]]);
				faces.push_back(v[q[2]]);
				faces.push_back(v[q[0]]);
				faces.push_back(v[q[2]]);
				faces.push_back(v[q[3]]);
			}
		}
		if (!faces.is_empty()) {
			Ref<TriangleMesh> tm;
			tm.instantiate();
			tm->create_from_faces(faces);
			p_gizmo->add_collision_triangles(tm);
		}
	}
	bool selected = is_selected(node);
	bool highlighted = hl_node == ObjectID(node->get_instance_id());
	if (!selected && !highlighted) {
		return;
	}
	_ensure_materials();

	if (highlighted && hl_body >= 0 && hl_body < (int)b->body.size() && b->body[hl_body] > 0) {
		int wb = b->body[hl_body];
		// A tint over the body's own visual meshes, seen through the rest of the model.
		Vector<Ref<Mesh>> meshes;
		Vector<Transform3D> xforms;
		node->collect_body_meshes(wb, meshes, xforms);
		for (int i = 0; i < meshes.size(); i++) {
			p_gizmo->add_mesh(meshes[i], tint, inv * xforms[i]);
		}
		if (meshes.is_empty()) { // no generated visuals (visuals = NONE): its geoms' wireframe
			PackedVector3Array world_lines;
			for (int g = ws->m->body_geomadr[wb]; g >= 0 && g < ws->m->body_geomadr[wb] + ws->m->body_geomnum[wb]; g++) {
				geom_wire_lines(ws->m, ws->d, g, world_lines);
			}
			for (int64_t i = 0; i < world_lines.size(); i++) {
				world_lines.set(i, inv.xform(world_lines[i]));
			}
			if (!world_lines.is_empty()) {
				p_gizmo->add_lines(world_lines, get_material("body_highlight", p_gizmo));
			}
		}
	}

	PackedVector3Array lines, hl_lines, handles;
	PackedInt32Array ids;
	for (int rj = 0; rj < (int)b->joint.size(); rj++) {
		bool hl = highlighted && rj == hl_joint;
		if (!selected && !hl) {
			continue;
		}
		JointGeom g;
		if (!joint_geom(node, rj, g)) {
			continue;
		}
		PackedVector3Array &L = hl ? hl_lines : lines;
		auto seg = [&](const Vector3 &a, const Vector3 &c) {
			L.push_back(inv.xform(a));
			L.push_back(inv.xform(c));
		};
		if (g.type == mjJNT_HINGE) {
			// The axis, the arc of the joint's range (a full circle when unlimited) and a spoke to the handle.
			seg(g.anchor - g.axis * g.r * 0.6, g.anchor + g.axis * g.r * 0.6);
			double a0 = g.limited ? g.lo : g.q - Math::PI, a1 = g.limited ? g.hi : g.q + Math::PI;
			int n = MAX(4, (int)(48 * (a1 - a0) / Math::TAU));
			Vector3 prev;
			for (int i = 0; i <= n; i++) {
				double a = a0 + (a1 - a0) * i / n;
				Vector3 p = g.anchor + g.u.rotated(g.axis, a - g.q) * g.r;
				if (i > 0) {
					seg(prev, p);
				}
				prev = p;
			}
			if (g.limited) {
				seg(g.anchor, g.anchor + g.u.rotated(g.axis, g.lo - g.q) * g.r);
				seg(g.anchor, g.anchor + g.u.rotated(g.axis, g.hi - g.q) * g.r);
			}
			seg(g.anchor, g.handle);
		} else {
			// The travel: the range when limited, with end ticks.
			double s0 = g.limited ? g.lo - g.qpos0 : g.q - g.qpos0 - 2 * g.r, s1 = g.limited ? g.hi - g.qpos0 : g.q - g.qpos0 + 2 * g.r;
			seg(g.anchor + g.axis * s0, g.anchor + g.axis * s1);
			Vector3 side = g.axis.cross(Math::abs(g.axis.y) < 0.9 ? Vector3(0, 1, 0) : Vector3(1, 0, 0)).normalized() * g.r * 0.25;
			if (g.limited) {
				for (double s : { s0, s1 }) {
					seg(g.anchor + g.axis * s - side, g.anchor + g.axis * s + side);
				}
			}
		}
		if (selected) {
			handles.push_back(inv.xform(g.handle));
			ids.push_back(rj);
		}
	}
	if (!lines.is_empty()) {
		p_gizmo->add_lines(lines, get_material("joint", p_gizmo));
	}
	if (!hl_lines.is_empty()) {
		p_gizmo->add_lines(hl_lines, get_material("joint_highlight", p_gizmo));
	}
	if (!handles.is_empty()) {
		p_gizmo->add_handles(handles, get_material("handles", p_gizmo), ids);
	}
}

String MujocoJointGizmoPlugin::_get_handle_name(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) const {
	JointGeom g;
	if (!joint_geom(_model(p_gizmo), p_id, g)) {
		return String();
	}
	return g.type == mjJNT_HINGE ? g.name + " (rad)" : g.name + " (m)";
}

Variant MujocoJointGizmoPlugin::_get_handle_value(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) const {
	JointGeom g;
	return joint_geom(_model(p_gizmo), p_id, g) ? Variant(g.q) : Variant();
}

void MujocoJointGizmoPlugin::_begin_handle_action(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary) {
	MujocoModel3D *node = _model(p_gizmo);
	JointGeom g;
	drag = Drag();
	if (!node || !joint_geom(node, p_id, g)) {
		return;
	}
	drag.joint = p_id;
	drag.q0 = g.q;
	drag.before = node->get_initial_joint_positions().duplicate();
	set_highlight(node, g.ref_body, p_id); // and in the inspector's body tree
}

void MujocoJointGizmoPlugin::_apply(MujocoModel3D *p_node, const String &p_joint, double p_q) {
	Dictionary jp = p_node->get_initial_joint_positions().duplicate();
	jp[p_joint] = p_q;
	p_node->set_initial_joint_positions(jp); // in the editor: applied at once, without recompiling
}

void MujocoJointGizmoPlugin::_set_handle(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary, Camera3D *p_camera, const Vector2 &p_point) {
	MujocoModel3D *node = _model(p_gizmo);
	JointGeom g;
	if (!node || !p_camera || drag.joint != p_id || !joint_geom(node, p_id, g)) {
		return;
	}
	// The joint's own motion doesn't move its anchor or axis: the drag geometry stays put.
	Vector3 from = p_camera->project_ray_origin(p_point);
	Vector3 dir = p_camera->project_ray_normal(p_point);
	double q;
	bool snap = Input::get_singleton()->is_key_pressed(KEY_CTRL);
	if (g.type == mjJNT_HINGE) {
		// The angle of the pointer on the joint's plane, unwrapped, relative to where the drag began.
		real_t denom = dir.dot(g.axis);
		if (Math::abs(denom) < 1e-3) {
			return; // looking along the plane
		}
		real_t t = (g.anchor - from).dot(g.axis) / denom;
		Vector3 v = from + dir * t - g.anchor;
		v -= g.axis * v.dot(g.axis);
		if (t < 0 || v.length() < 1e-6) {
			return;
		}
		if (!drag.started) {
			drag.ref_dir = g.u; // any fixed in-plane direction; u turns with the joint, so take it once
		}
		double raw = Math::atan2(g.axis.dot(drag.ref_dir.cross(v)), drag.ref_dir.dot(v));
		if (!drag.started) {
			drag.started = true;
			drag.last_raw = raw;
			return;
		}
		double delta = Math::fposmod(raw - drag.last_raw + Math::PI, Math::TAU) - Math::PI;
		drag.accum += delta;
		drag.last_raw = raw;
		q = drag.q0 + drag.accum;
		if (snap) {
			double step = Math::deg_to_rad(5.0);
			q = Math::round(q / step) * step;
		}
	} else {
		// The point on the joint's line nearest the pointer ray, relative to where the drag began.
		Vector3 w0 = g.anchor - from;
		real_t bb = g.axis.dot(dir);
		real_t denom = 1 - bb * bb;
		if (denom < 1e-6) {
			return; // looking along the axis
		}
		double s = (bb * dir.dot(w0) - g.axis.dot(w0)) / denom;
		if (!drag.started) {
			drag.started = true;
			drag.s0 = s;
			return;
		}
		q = drag.q0 + (s - drag.s0);
		if (snap) {
			q = Math::round(q / 0.01) * 0.01;
		}
	}
	if (g.limited) {
		q = CLAMP(q, g.lo, g.hi);
	}
	_apply(node, g.name, q);
}

void MujocoJointGizmoPlugin::_commit_handle(const Ref<EditorNode3DGizmo> &p_gizmo, int32_t p_id, bool p_secondary, const Variant &p_restore, bool p_cancel) {
	MujocoModel3D *node = _model(p_gizmo);
	if (!node || drag.joint != p_id) {
		drag = Drag();
		return;
	}
	Dictionary before = drag.before;
	drag = Drag();
	if (p_cancel) {
		node->set_initial_joint_positions(before);
		return;
	}
	Dictionary after = node->get_initial_joint_positions().duplicate();
	if (after == before || !plugin) {
		return;
	}
	JointGeom g;
	joint_geom(node, p_id, g);
	EditorUndoRedoManager *ur = plugin->get_undo_redo();
	ur->create_action(vformat("Pose Joint %s", g.name), UndoRedo::MERGE_DISABLE, node);
	ur->add_do_property(node, "initial_joint_positions", after);
	ur->add_undo_property(node, "initial_joint_positions", before);
	ur->commit_action(false); // already applied
}

void MujocoJointGizmoPlugin::set_highlight(MujocoModel3D *p_node, int p_ref_body, int p_ref_joint) {
	ObjectID old = hl_node;
	ObjectID id = p_node ? ObjectID(p_node->get_instance_id()) : ObjectID();
	if (old == id && hl_body == p_ref_body && hl_joint == p_ref_joint) {
		return;
	}
	hl_node = id;
	hl_body = p_ref_body;
	hl_joint = p_ref_joint;
	if (old != id) {
		if (MujocoModel3D *o = Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(old))) {
			o->update_gizmos();
		}
	}
	if (p_node) {
		p_node->update_gizmos();
		if (inspector) {
			inspector->select_in_tree(p_node, p_ref_body, p_ref_joint);
		}
	}
}

int MujocoJointGizmoPlugin::get_highlight_body(const MujocoModel3D *p_node) const {
	return p_node && hl_node == ObjectID(p_node->get_instance_id()) ? hl_body : -1;
}

int MujocoJointGizmoPlugin::get_highlight_joint(const MujocoModel3D *p_node) const {
	return p_node && hl_node == ObjectID(p_node->get_instance_id()) ? hl_joint : -1;
}

int MujocoJointGizmoPlugin::body_at(MujocoModel3D *p_node, Camera3D *p_camera, const Vector2 &p_point) {
	MujocoWorldState *ws = p_node ? p_node->get_world_state() : nullptr;
	InstanceBinding *b = ws ? ws->binding_for(p_node) : nullptr;
	if (!b || !ws->m || !ws->d || !p_camera) {
		return -1;
	}
	mjtNum pnt[3], vec[3];
	vec_to_mj(p_camera->project_ray_origin(p_point), pnt);
	vec_to_mj(p_camera->project_ray_normal(p_point), vec);
	int geom = -1;
	mjtNum dist = mj_ray(ws->m, ws->d, pnt, vec, nullptr, 1, -1, &geom, nullptr);
	if (dist < 0 || geom < 0) {
		return -1;
	}
	int wb = ws->m->geom_bodyid[geom];
	for (int rb = 1; rb < (int)b->body.size(); rb++) {
		if (b->body[rb] == wb) {
			return rb;
		}
	}
	return -1;
}

bool MujocoJointGizmoPlugin::over_handle(MujocoModel3D *p_node, Camera3D *p_camera, const Vector2 &p_point) {
	MujocoWorldState *ws = p_node ? p_node->get_world_state() : nullptr;
	InstanceBinding *b = ws ? ws->binding_for(p_node) : nullptr;
	if (!b || !p_camera) {
		return false;
	}
	for (int rj = 0; rj < (int)b->joint.size(); rj++) {
		JointGeom g;
		if (joint_geom(p_node, rj, g) && !p_camera->is_position_behind(g.handle) && p_camera->unproject_position(g.handle).distance_to(p_point) < 12) {
			return true;
		}
	}
	return false;
}

} // namespace godot_mujoco
