// Instance overrides (SPEC §5.2, §6.5): "<kind>/<name>/<attribute>" -> value.
// Applied to the instance's spec copy at compile time; the attributes in the runtime table are
// also written to mjModel directly while running, without recompiling.
#pragma once

#include <mujoco/mujoco.h>

#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/variant.hpp>

#include <vector>

namespace godot_mujoco {

using namespace godot;

struct OverrideKey {
	String kind;
	String name;
	String attr;
	mjtObj type = mjOBJ_UNKNOWN;
};

bool parse_override_key(const String &p_key, OverrideKey &r_key);

// Applies overrides to a spec copy. Unknown keys and bad values go to r_warnings; returns true if
// any override is structural (not in the runtime table), which needs a per-instance reference model.
bool apply_overrides_to_spec(mjSpec *p_spec, const Dictionary &p_overrides, PackedStringArray &r_warnings);

struct RuntimeAttr {
	mjtObj type;
	const char *kind;
	const char *attr;
	Variant::Type value_type;
	Variant (*get)(const mjModel *m, int id);
	// Writes the value; returns an error message or "".
	String (*set)(mjModel *m, int id, const Variant &v);
	bool needs_set_const; // mass and inertia: derived constants must be recomputed
};

const std::vector<RuntimeAttr> &runtime_attrs();
const RuntimeAttr *find_runtime_attr(mjtObj p_type, const String &p_attr);
// Recomputes constants after mass or inertia changes, without touching the simulation state.
void refresh_model_constants(mjModel *m, mjData *d);
// Bounding sphere and box of a primitive geom after a size change.
void update_geom_bounds(mjModel *m, int g);
// After changing a geom's collision bits, size, margin or gap at runtime: MuJoCo's per-body
// broadphase data (OR'd contype/conaffinity, margin, bounding-volume hierarchy) is computed at
// compile time and must follow, or the change is ignored by collision detection.
void refresh_body_collision(mjModel *m, int body);

} // namespace godot_mujoco
