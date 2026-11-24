// Mouse perturbation (like MuJoCo's viewer): drag a MuJoCo body, or a Godot rigid body, with a
// critically damped spring from the grabbed point to the cursor. Add a MujocoPerturber anywhere in
// the scene; Ctrl + left drag grabs (configurable), the wheel moves the drag plane nearer or farther.
#pragma once

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>

#include "mujoco_handles.h"

namespace godot_mujoco {

using namespace godot;

class MujocoPerturber : public Node {
	GDCLASS(MujocoPerturber, Node)

public:
	enum Modifier {
		MODIFIER_CTRL,
		MODIFIER_SHIFT,
		MODIFIER_ALT,
		MODIFIER_NONE,
	};

private:
	bool enabled = true;
	Modifier modifier = MODIFIER_CTRL;
	MouseButton button = MOUSE_BUTTON_LEFT;
	double frequency = 2.5; // Hz: how fast the grabbed point follows the cursor
	double damping_ratio = 1.0;
	double max_acceleration = 60.0; // m/s^2, times the grabbed mass
	bool grab_godot_bodies = true;
	bool show_line = true;
	NodePath camera_path;

	Ref<MujocoBody> grabbed_body;
	ObjectID grabbed_rigid;
	Vector3 local_point; // in the grabbed body's frame
	Vector3 target;
	Vector3 plane_normal;
	Vector3 prev_point;
	bool has_prev = false;
	Vector3 last_force;
	MeshInstance3D *line = nullptr;

	Camera3D *_camera() const;
	bool _modifier_held(const Ref<InputEvent> &p_event) const;
	bool _ray(const Vector2 &p_screen, Vector3 &r_origin, Vector3 &r_dir) const;
	bool _grab_point(Transform3D &r_xform, double &r_mass) const;
	void _draw(const Vector3 &p_from);

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	void _input(const Ref<InputEvent> &p_event) override;

	bool grab_at(const Vector2 &p_screen_position);
	void drag_to(const Vector2 &p_screen_position);
	void push_plane(double p_distance);
	void release();
	bool is_dragging() const;
	// A Variant, not Object *: returning a RefCounted (the body handle) as Object * from an extension
	// method leaves the caller releasing a reference it never took (DECISIONS.md D52).
	Variant get_grabbed() const;
	Vector3 get_drag_force() const { return last_force; }
	Vector3 get_drag_target() const { return target; }

	void set_enabled(bool p_enabled);
	bool is_enabled() const { return enabled; }
	void set_modifier(Modifier p_modifier) { modifier = p_modifier; }
	Modifier get_modifier() const { return modifier; }
	void set_button(MouseButton p_button) { button = p_button; }
	MouseButton get_button() const { return button; }
	void set_frequency(double p_hz) { frequency = MAX(0.01, p_hz); }
	double get_frequency() const { return frequency; }
	void set_damping_ratio(double p_ratio) { damping_ratio = MAX(0.0, p_ratio); }
	double get_damping_ratio() const { return damping_ratio; }
	void set_max_acceleration(double p_accel) { max_acceleration = MAX(0.0, p_accel); }
	double get_max_acceleration() const { return max_acceleration; }
	void set_grab_godot_bodies(bool p_grab) { grab_godot_bodies = p_grab; }
	bool get_grab_godot_bodies() const { return grab_godot_bodies; }
	void set_show_line(bool p_show) { show_line = p_show; }
	bool get_show_line() const { return show_line; }
	void set_camera_path(const NodePath &p_path) { camera_path = p_path; }
	NodePath get_camera_path() const { return camera_path; }
};

} // namespace godot_mujoco

VARIANT_ENUM_CAST(godot_mujoco::MujocoPerturber::Modifier);
