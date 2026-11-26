#include "mujoco_contact_params.h"
#include "mujoco_overrides.h"

#include <godot_cpp/classes/physics_material.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <mutex>
#include <set>
#include <utility>

namespace godot_mujoco {

static const char *META_FRICTION = "mujoco_friction";
static const char *META_CONDIM = "mujoco_condim";
static const char *META_PRIORITY = "mujoco_priority";
static const char *META_SOLREF = "mujoco_solref";
static const char *META_SOLIMP = "mujoco_solimp";
static const char *META_MARGIN = "mujoco_margin";
static const char *META_GAP = "mujoco_gap";

PackedStringArray contact_meta_keys() {
	PackedStringArray keys;
	for (const char *k : { META_FRICTION, META_CONDIM, META_PRIORITY, META_SOLREF, META_SOLIMP, META_MARGIN, META_GAP }) {
		keys.push_back(k);
	}
	return keys;
}

// Each bad key is reported once per body: bodies are re-read on every recompile and handover.
static void warn_once(const CollisionObject3D *p_body, const char *p_key, const String &p_expected, const Variant &p_value) {
	static std::mutex mutex;
	static std::set<std::pair<uint64_t, String>> reported;
	{
		std::lock_guard<std::mutex> lock(mutex);
		if (!reported.insert({ (uint64_t)p_body->get_instance_id(), String(p_key) }).second) {
			return;
		}
	}
	UtilityFunctions::push_warning(vformat("MuJoCo: metadata '%s' on '%s' must be %s (got %s); ignored.",
			p_key, p_body->get_name(), p_expected, p_value.stringify()));
}

static bool is_number(const Variant &v) {
	return v.get_type() == Variant::FLOAT || v.get_type() == Variant::INT;
}

// A Variant holding numbers: Vector2/3, Array or packed arrays. Returns false if any entry isn't a number.
static bool to_numbers(const Variant &v, std::vector<double> &r) {
	r.clear();
	switch (v.get_type()) {
		case Variant::VECTOR2: {
			Vector2 x = v;
			r = { x.x, x.y };
			return true;
		}
		case Variant::VECTOR3: {
			Vector3 x = v;
			r = { x.x, x.y, x.z };
			return true;
		}
		case Variant::ARRAY:
		case Variant::PACKED_FLOAT32_ARRAY:
		case Variant::PACKED_FLOAT64_ARRAY:
		case Variant::PACKED_INT32_ARRAY:
		case Variant::PACKED_INT64_ARRAY: {
			Array a = v;
			for (int i = 0; i < a.size(); i++) {
				if (!is_number(a[i])) {
					return false;
				}
				r.push_back((double)a[i]);
			}
			return true;
		}
		default:
			return false;
	}
}

ContactParams read_contact_params(const CollisionObject3D *p_body) {
	ContactParams p;
	if (!p_body) {
		return p;
	}
	Ref<PhysicsMaterial> mat;
	if (const StaticBody3D *sb = Object::cast_to<StaticBody3D>(p_body)) { // also AnimatableBody3D
		mat = sb->get_physics_material_override();
	} else if (const RigidBody3D *rb = Object::cast_to<RigidBody3D>(p_body)) {
		mat = rb->get_physics_material_override();
	}
	if (mat.is_valid()) {
		p.friction[0] = mat->get_friction();
		p.bounce = mat->get_bounce();
	}

	std::vector<double> n;
	if (p_body->has_meta(META_FRICTION)) {
		Variant v = p_body->get_meta(META_FRICTION);
		if (is_number(v) && (double)v >= 0) {
			p.friction[0] = (double)v;
		} else if (v.get_type() == Variant::VECTOR3 && to_numbers(v, n) && n[0] >= 0 && n[1] >= 0 && n[2] >= 0) {
			p.friction[0] = n[0];
			p.friction[1] = n[1];
			p.friction[2] = n[2];
		} else {
			warn_once(p_body, META_FRICTION, "a number or a Vector3 (sliding, torsional, rolling), all >= 0", v);
		}
	}
	if (p_body->has_meta(META_CONDIM)) {
		Variant v = p_body->get_meta(META_CONDIM);
		int c = v.get_type() == Variant::INT ? (int)v : 0;
		if (c == 1 || c == 3 || c == 4 || c == 6) {
			p.condim = c;
		} else {
			warn_once(p_body, META_CONDIM, "an int: 1, 3, 4 or 6", v);
		}
	}
	if (p_body->has_meta(META_PRIORITY)) {
		Variant v = p_body->get_meta(META_PRIORITY);
		if (v.get_type() == Variant::INT && (int)v >= 0) {
			p.priority = (int)v;
		} else {
			warn_once(p_body, META_PRIORITY, "an int >= 0", v);
		}
	}
	if (p_body->has_meta(META_SOLREF)) {
		Variant v = p_body->get_meta(META_SOLREF);
		if (to_numbers(v, n) && n.size() == 2) {
			p.has_solref = true;
			p.solref[0] = n[0];
			p.solref[1] = n[1];
		} else {
			warn_once(p_body, META_SOLREF, "a Vector2 (time constant, damping ratio)", v);
		}
	}
	if (p_body->has_meta(META_SOLIMP)) {
		Variant v = p_body->get_meta(META_SOLIMP);
		if (to_numbers(v, n) && (n.size() == 3 || n.size() == 5)) {
			for (size_t i = 0; i < n.size(); i++) {
				p.solimp[i] = n[i];
			}
		} else {
			warn_once(p_body, META_SOLIMP, "a Vector3 or an array of 3 or 5 numbers (dmin, dmax, width, midpoint, power)", v);
		}
	}
	if (p_body->has_meta(META_MARGIN)) {
		Variant v = p_body->get_meta(META_MARGIN);
		if (is_number(v) && (double)v >= 0) {
			p.margin = (double)v;
		} else {
			warn_once(p_body, META_MARGIN, "a number >= 0", v);
		}
	}
	if (p_body->has_meta(META_GAP)) {
		Variant v = p_body->get_meta(META_GAP);
		if (is_number(v) && (double)v >= 0) {
			p.gap = (double)v;
		} else {
			warn_once(p_body, META_GAP, "a number >= 0", v);
		}
	}
	return p;
}

void apply_contact_params(mjModel *m, int g, const ContactParams &p) {
	if (!m || g < 0 || g >= m->ngeom) {
		return;
	}
	mju_copy3(m->geom_friction + 3 * g, p.friction);
	m->geom_condim[g] = p.condim;
	set_geom_bounce(m, g, p.bounce); // priority and solref from bounce (D56)
	if (p.priority >= 0) {
		m->geom_priority[g] = p.priority;
	}
	if (p.has_solref) {
		m->geom_solref[mjNREF * g] = p.solref[0];
		m->geom_solref[mjNREF * g + 1] = p.solref[1];
	}
	mju_copy(m->geom_solimp + mjNIMP * g, p.solimp, mjNIMP);
	m->geom_margin[g] = p.margin;
	m->geom_gap[g] = p.gap;
}

void apply_contact_params(mjsGeom *g, const ContactParams &p) {
	if (!g) {
		return;
	}
	mju_copy3(g->friction, p.friction);
	g->condim = p.condim;
	set_spec_geom_bounce(g, p.bounce);
	if (p.priority >= 0) {
		g->priority = p.priority;
	}
	if (p.has_solref) {
		g->solref[0] = p.solref[0];
		g->solref[1] = p.solref[1];
	}
	mju_copy(g->solimp, p.solimp, mjNIMP);
	g->margin = p.margin;
	g->gap = p.gap;
}

} // namespace godot_mujoco
