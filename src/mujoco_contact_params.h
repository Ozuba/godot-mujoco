// Contact parameters of a Godot body inside MuJoCo (DECISIONS.md D65): what its shared, mirrored,
// adopted or coupled geoms use. Read from the body's PhysicsMaterial (friction, bounce) and from
// optional metadata on the body (CollisionObject3D):
//
//   mujoco_friction   float (sliding), or Vector3 (sliding, torsional, rolling); replaces the
//                     material's friction
//   mujoco_condim     int: 1 (frictionless), 3 (sliding), 4 (+ torsional), 6 (+ rolling)
//   mujoco_priority   int: contact priority; the higher geom's parameters win outright
//   mujoco_solref     Vector2 (time constant, damping ratio); replaces the bounce mapping (D56)
//   mujoco_solimp     Vector3 (dmin, dmax, width), or an array of 3 or 5 numbers
//                     (dmin, dmax, width, midpoint, power)
//   mujoco_margin     float >= 0: contact detection margin (m)
//   mujoco_gap        float >= 0: part of the margin where contacts don't push yet (m)
//
// Without metadata, the result is what the addon did before: the material's sliding friction,
// MuJoCo's default torsional and rolling friction with condim 3, and bounce as a damping ratio with
// priority 1 for bouncy bodies.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/collision_object3d.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

namespace godot_mujoco {

using namespace godot;

struct ContactParams {
	mjtNum friction[3] = { 1.0, 0.005, 0.0001 }; // MuJoCo's defaults, sliding from the material
	double bounce = 0.0; // PhysicsMaterial.bounce
	int condim = 3;
	int priority = -1; // -1: automatic (1 for bouncy bodies, else 0)
	bool has_solref = false;
	mjtNum solref[2] = { 0.02, 1.0 };
	mjtNum solimp[5] = { 0.9, 0.95, 0.001, 0.5, 2.0 }; // MuJoCo's defaults
	mjtNum margin = 0.0;
	mjtNum gap = 0.0;
};

// Reads the body's material and metadata. Metadata with a wrong type or value is ignored and
// reported once per body and key (push_warning).
ContactParams read_contact_params(const CollisionObject3D *p_body);

// Writes every contact field of geom g, so a reused spare carries nothing over from its last body.
void apply_contact_params(mjModel *m, int g, const ContactParams &p);

// The same for a geom being added to a spec.
void apply_contact_params(mjsGeom *g, const ContactParams &p);

// The metadata keys above, for documentation checks and editors.
PackedStringArray contact_meta_keys();

} // namespace godot_mujoco
