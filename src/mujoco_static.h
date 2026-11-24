// Godot bodies represented in the MuJoCo world: shared static geometry (SPEC §6.4) as fixed geoms
// on the world body, and mirrors (SPEC §7.3) as mocap bodies following moving Godot bodies.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <vector>

namespace godot {
class CollisionObject3D;
}

namespace godot_mujoco {

using namespace godot;

// A shared or mirrored body and what it looked like when the world was compiled, to notice changes.
struct StaticWatch {
	ObjectID body;
	Transform3D xform;
	uint32_t layer = 0;
	uint32_t mask = 0;
	int shape_count = 0;
	bool check_transform = true; // mirrors move every tick; only their layers and shapes matter
};

// A mirrored Godot body: its mocap body name (resolved to an id after compiling).
struct MirrorRecord {
	ObjectID node;
	RID rid;
	String body_name;
	int mocap = -1;
};

struct GodotShareResult {
	std::vector<StaticWatch> watched;
	std::vector<std::pair<String, ObjectID>> geoms; // geom name -> owning Godot body
	std::vector<ObjectID> shapes; // Shape3D resources, to watch their `changed` signal
	std::vector<MirrorRecord> mirrors;
	PackedStringArray warnings;
};

struct GodotShareSettings {
	bool share_static = true;
	uint32_t share_layers = 1;
	double share_radius = 0.0;
	std::vector<Vector3> centers; // MuJoCo instances, for share_radius
	uint32_t mirror_layers = 1;
	std::vector<ObjectID> skip; // adopted bodies: simulated by MuJoCo, not mirrored
};

// Adds the shared static geometry and mirrors of the World3D p_world_id found under p_scan_root.
void share_godot_bodies(mjSpec *p_spec, Node *p_scan_root, uint64_t p_world_id, const GodotShareSettings &p_settings, GodotShareResult &r_result);

// True if a watched body changed since it was compiled (moved, layers, shapes, freed).
bool static_watch_changed(const StaticWatch &p_watch);

// A Godot shape and its pose relative to its body.
struct ShapeDesc {
	Ref<Shape3D> shape;
	Transform3D local;
};

// Adds a Godot body's shapes as geoms on p_body (collisions off: layer and mask 0), for exact
// adoption slots (SPEC §7.5). Geom names are p_prefix/<index>.
void add_godot_shapes(mjSpec *p_spec, mjsBody *p_body, const std::vector<ShapeDesc> &p_shapes, const String &p_prefix, PackedStringArray &r_warnings);

// Bodies whose appearance or disappearance changes the MuJoCo world (shared or mirrored types).
bool is_shareable_type(Node *p_node);

} // namespace godot_mujoco
