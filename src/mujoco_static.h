// Shared static geometry (SPEC §6.4): StaticBody3D collision shapes copied into the MuJoCo world
// as fixed geoms on the world body.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <vector>

namespace godot_mujoco {

using namespace godot;

// A shared body and what it looked like when the world was compiled, to notice changes.
struct StaticWatch {
	ObjectID body;
	Transform3D xform;
	uint32_t layer = 0;
	uint32_t mask = 0;
	int shape_count = 0;
};

struct StaticShareResult {
	std::vector<StaticWatch> watched;
	std::vector<std::pair<String, ObjectID>> geoms; // geom name -> owning StaticBody3D
	std::vector<ObjectID> shapes; // Shape3D resources, to watch their `changed` signal
	PackedStringArray warnings;
};

struct StaticShareSettings {
	uint32_t layers = 1;
	double radius = 0.0;
	std::vector<Vector3> centers; // MuJoCo instances, for share_radius
};

// Adds the shared static geometry of the World3D p_world_id found under p_scan_root to p_spec.
void share_static_geometry(mjSpec *p_spec, Node *p_scan_root, uint64_t p_world_id, const StaticShareSettings &p_settings, StaticShareResult &r_result);

// True if a watched body changed since it was shared (moved, layers, shapes, freed).
bool static_watch_changed(const StaticWatch &p_watch);

} // namespace godot_mujoco
