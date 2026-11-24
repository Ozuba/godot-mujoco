#include "mujoco_perturber.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/immediate_mesh.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot_mujoco {

Camera3D *MujocoPerturber::_camera() const {
	if (!camera_path.is_empty()) {
		if (Camera3D *c = Object::cast_to<Camera3D>(get_node_or_null(camera_path))) {
			return c;
		}
	}
	Viewport *vp = get_viewport();
	return vp ? vp->get_camera_3d() : nullptr;
}

bool MujocoPerturber::_modifier_held(const Ref<InputEvent> &p_event) const {
	Ref<InputEventWithModifiers> m = p_event;
	if (m.is_null()) {
		return false;
	}
	switch (modifier) {
		case MODIFIER_CTRL:
			return m->is_ctrl_pressed();
		case MODIFIER_SHIFT:
			return m->is_shift_pressed();
		case MODIFIER_ALT:
			return m->is_alt_pressed();
		default:
			return true;
	}
}

bool MujocoPerturber::_ray(const Vector2 &p_screen, Vector3 &r_origin, Vector3 &r_dir) const {
	Camera3D *cam = _camera();
	if (!cam) {
		return false;
	}
	r_origin = cam->project_ray_origin(p_screen);
	r_dir = cam->project_ray_normal(p_screen);
	return true;
}

// The grabbed body's pose and the mass the spring is scaled by (the subtree for MuJoCo bodies, so a
// hand and a whole arm feel alike, as in MuJoCo's viewer).
bool MujocoPerturber::_grab_point(Transform3D &r_xform, double &r_mass) const {
	if (grabbed_body.is_valid()) {
		if (!grabbed_body->is_valid()) {
			return false;
		}
		r_xform = grabbed_body->get_global_transform();
		r_mass = grabbed_body->get_subtree_mass();
		return true;
	}
	RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(grabbed_rigid));
	if (!rb || !rb->is_inside_tree()) {
		return false;
	}
	r_xform = rb->get_global_transform();
	r_mass = rb->get_mass();
	return true;
}

bool MujocoPerturber::grab_at(const Vector2 &p_screen_position) {
	release();
	Vector3 origin, dir;
	Camera3D *cam = _camera();
	if (!enabled || !_ray(p_screen_position, origin, dir) || !cam->get_world_3d().is_valid()) {
		return false;
	}
	PhysicsDirectSpaceState3D *space = cam->get_world_3d()->get_direct_space_state();
	if (!space) {
		return false;
	}
	Ref<PhysicsRayQueryParameters3D> q = PhysicsRayQueryParameters3D::create(origin, origin + dir * cam->get_far());
	Dictionary hit = space->intersect_ray(q);
	if (hit.is_empty()) {
		return false;
	}
	Object *collider = hit.get("collider", Variant());
	Vector3 point = hit.get("position", Vector3());
	if (MujocoBody *b = Object::cast_to<MujocoBody>(collider)) {
		grabbed_body = Ref<MujocoBody>(b); // proxies report their body's handle (SPEC §7.2)
	} else if (RigidBody3D *rb = Object::cast_to<RigidBody3D>(collider)) {
		if (!grab_godot_bodies || rb->is_freeze_enabled()) {
			return false;
		}
		grabbed_rigid = ObjectID(rb->get_instance_id());
	} else {
		return false;
	}
	Transform3D xf;
	double mass;
	if (!_grab_point(xf, mass)) {
		release();
		return false;
	}
	local_point = xf.affine_inverse().xform(point);
	target = point;
	plane_normal = -dir;
	has_prev = false;
	emit_signal("grabbed", get_grabbed());
	set_physics_process(true);
	return true;
}

void MujocoPerturber::drag_to(const Vector2 &p_screen_position) {
	Vector3 origin, dir;
	if (!is_dragging() || !_ray(p_screen_position, origin, dir)) {
		return;
	}
	// Intersect with the camera-facing plane through the current target.
	double denom = dir.dot(plane_normal);
	if (Math::abs(denom) < 1e-6) {
		return;
	}
	double t = (target - origin).dot(plane_normal) / denom;
	if (t > 0) {
		target = origin + dir * t;
	}
}

void MujocoPerturber::push_plane(double p_distance) {
	if (is_dragging()) {
		target -= plane_normal * p_distance;
	}
}

void MujocoPerturber::release() {
	if (!is_dragging()) {
		return;
	}
	Variant was = get_grabbed();
	grabbed_body.unref();
	grabbed_rigid = ObjectID();
	last_force = Vector3();
	if (line) {
		Ref<ImmediateMesh> mesh = line->get_mesh();
		if (mesh.is_valid()) {
			mesh->clear_surfaces();
		}
	}
	emit_signal("released", was);
}

bool MujocoPerturber::is_dragging() const {
	return grabbed_body.is_valid() || grabbed_rigid.is_valid();
}

Variant MujocoPerturber::get_grabbed() const {
	if (grabbed_body.is_valid()) {
		return grabbed_body;
	}
	return ObjectDB::get_instance(grabbed_rigid);
}

void MujocoPerturber::set_enabled(bool p_enabled) {
	enabled = p_enabled;
	if (!enabled) {
		release();
	}
}

void MujocoPerturber::_input(const Ref<InputEvent> &p_event) {
	if (!enabled || Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	Ref<InputEventMouseButton> mb = p_event;
	if (mb.is_valid()) {
		if (mb->get_button_index() == button) {
			if (mb->is_pressed() && _modifier_held(mb)) {
				if (grab_at(mb->get_position())) {
					get_viewport()->set_input_as_handled();
				}
			} else if (!mb->is_pressed() && is_dragging()) {
				release();
				get_viewport()->set_input_as_handled();
			}
		} else if (is_dragging() && mb->is_pressed() && (mb->get_button_index() == MOUSE_BUTTON_WHEEL_UP || mb->get_button_index() == MOUSE_BUTTON_WHEEL_DOWN)) {
			push_plane(mb->get_button_index() == MOUSE_BUTTON_WHEEL_UP ? 0.05 : -0.05);
			get_viewport()->set_input_as_handled();
		}
		return;
	}
	Ref<InputEventMouseMotion> mm = p_event;
	if (mm.is_valid() && is_dragging()) {
		drag_to(mm->get_position());
		get_viewport()->set_input_as_handled();
	}
}

void MujocoPerturber::_draw(const Vector3 &p_from) {
	if (!show_line) {
		return;
	}
	if (!line) {
		line = memnew(MeshInstance3D);
		line->set_name("_PerturbLine");
		Ref<ImmediateMesh> mesh;
		mesh.instantiate();
		line->set_mesh(mesh);
		Ref<StandardMaterial3D> mat;
		mat.instantiate();
		mat->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
		mat->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
		mat->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, true);
		line->set_material_override(mat);
		line->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
		add_child(line, false, INTERNAL_MODE_BACK);
	}
	Ref<ImmediateMesh> mesh = line->get_mesh();
	mesh->clear_surfaces();
	mesh->surface_begin(Mesh::PRIMITIVE_LINES);
	Color c(1.0, 0.85, 0.2);
	auto seg = [&](const Vector3 &a, const Vector3 &b) {
		mesh->surface_set_color(c);
		mesh->surface_add_vertex(a);
		mesh->surface_set_color(c);
		mesh->surface_add_vertex(b);
	};
	seg(p_from, target);
	const double s = 0.02;
	seg(target - Vector3(s, 0, 0), target + Vector3(s, 0, 0));
	seg(target - Vector3(0, s, 0), target + Vector3(0, s, 0));
	seg(target - Vector3(0, 0, s), target + Vector3(0, 0, s));
	mesh->surface_end();
}

void MujocoPerturber::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			set_process_input(!Engine::get_singleton()->is_editor_hint());
			set_physics_process(false);
			break;
		case NOTIFICATION_PHYSICS_PROCESS: {
			if (!is_dragging()) {
				set_physics_process(false);
				break;
			}
			Transform3D xf;
			double mass;
			if (!_grab_point(xf, mass)) {
				release();
				break;
			}
			double dt = get_physics_process_delta_time();
			Vector3 p = xf.xform(local_point);
			Vector3 v = has_prev && dt > 0 ? (p - prev_point) / dt : Vector3();
			prev_point = p;
			has_prev = true;
			// Critically damped spring per unit mass; the force is re-applied every tick (applied
			// forces last one tick), and capped so a far drag can't fling the body.
			double w = Math::TAU * frequency;
			Vector3 accel = (target - p) * (w * w) - v * (2.0 * damping_ratio * w);
			if (max_acceleration > 0 && accel.length() > max_acceleration) {
				accel = accel.normalized() * max_acceleration;
			}
			last_force = accel * mass;
			if (grabbed_body.is_valid()) {
				grabbed_body->apply_force(last_force, p);
			} else if (RigidBody3D *rb = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(grabbed_rigid))) {
				rb->apply_force(last_force, p - rb->get_global_position());
			}
			_draw(p);
		} break;
	}
}

void MujocoPerturber::_bind_methods() {
	ClassDB::bind_method(D_METHOD("grab_at", "screen_position"), &MujocoPerturber::grab_at);
	ClassDB::bind_method(D_METHOD("drag_to", "screen_position"), &MujocoPerturber::drag_to);
	ClassDB::bind_method(D_METHOD("push_plane", "distance"), &MujocoPerturber::push_plane);
	ClassDB::bind_method(D_METHOD("release"), &MujocoPerturber::release);
	ClassDB::bind_method(D_METHOD("is_dragging"), &MujocoPerturber::is_dragging);
	ClassDB::bind_method(D_METHOD("get_grabbed"), &MujocoPerturber::get_grabbed);
	ClassDB::bind_method(D_METHOD("get_drag_force"), &MujocoPerturber::get_drag_force);
	ClassDB::bind_method(D_METHOD("get_drag_target"), &MujocoPerturber::get_drag_target);

	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &MujocoPerturber::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &MujocoPerturber::is_enabled);
	ClassDB::bind_method(D_METHOD("set_modifier", "modifier"), &MujocoPerturber::set_modifier);
	ClassDB::bind_method(D_METHOD("get_modifier"), &MujocoPerturber::get_modifier);
	ClassDB::bind_method(D_METHOD("set_button", "button"), &MujocoPerturber::set_button);
	ClassDB::bind_method(D_METHOD("get_button"), &MujocoPerturber::get_button);
	ClassDB::bind_method(D_METHOD("set_frequency", "hz"), &MujocoPerturber::set_frequency);
	ClassDB::bind_method(D_METHOD("get_frequency"), &MujocoPerturber::get_frequency);
	ClassDB::bind_method(D_METHOD("set_damping_ratio", "ratio"), &MujocoPerturber::set_damping_ratio);
	ClassDB::bind_method(D_METHOD("get_damping_ratio"), &MujocoPerturber::get_damping_ratio);
	ClassDB::bind_method(D_METHOD("set_max_acceleration", "acceleration"), &MujocoPerturber::set_max_acceleration);
	ClassDB::bind_method(D_METHOD("get_max_acceleration"), &MujocoPerturber::get_max_acceleration);
	ClassDB::bind_method(D_METHOD("set_grab_godot_bodies", "grab"), &MujocoPerturber::set_grab_godot_bodies);
	ClassDB::bind_method(D_METHOD("get_grab_godot_bodies"), &MujocoPerturber::get_grab_godot_bodies);
	ClassDB::bind_method(D_METHOD("set_show_line", "show"), &MujocoPerturber::set_show_line);
	ClassDB::bind_method(D_METHOD("get_show_line"), &MujocoPerturber::get_show_line);
	ClassDB::bind_method(D_METHOD("set_camera_path", "path"), &MujocoPerturber::set_camera_path);
	ClassDB::bind_method(D_METHOD("get_camera_path"), &MujocoPerturber::get_camera_path);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "modifier", PROPERTY_HINT_ENUM, "Ctrl,Shift,Alt,None"), "set_modifier", "get_modifier");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "button", PROPERTY_HINT_ENUM, "Left:1,Right:2,Middle:3"), "set_button", "get_button");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "frequency", PROPERTY_HINT_RANGE, "0.1,20,0.1,suffix:Hz"), "set_frequency", "get_frequency");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damping_ratio", PROPERTY_HINT_RANGE, "0,3,0.05"), "set_damping_ratio", "get_damping_ratio");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_acceleration", PROPERTY_HINT_RANGE, "0,500,1,suffix:m/s²"), "set_max_acceleration", "get_max_acceleration");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "grab_godot_bodies"), "set_grab_godot_bodies", "get_grab_godot_bodies");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "show_line"), "set_show_line", "get_show_line");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "camera_path", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Camera3D"), "set_camera_path", "get_camera_path");

	ADD_SIGNAL(MethodInfo("grabbed", PropertyInfo(Variant::OBJECT, "body")));
	ADD_SIGNAL(MethodInfo("released", PropertyInfo(Variant::OBJECT, "body")));

	BIND_ENUM_CONSTANT(MODIFIER_CTRL);
	BIND_ENUM_CONSTANT(MODIFIER_SHIFT);
	BIND_ENUM_CONSTANT(MODIFIER_ALT);
	BIND_ENUM_CONSTANT(MODIFIER_NONE);
}

} // namespace godot_mujoco
