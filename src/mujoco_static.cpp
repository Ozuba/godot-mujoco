#include "mujoco_static.h"
#include "mujoco_overrides.h"

#include "mj_util.h"
#include "mujoco_trimesh.h"

#include <algorithm>

#include <godot_cpp/classes/animatable_body3d.hpp>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/capsule_shape3d.hpp>
#include <godot_cpp/classes/character_body3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/concave_polygon_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/height_map_shape3d.hpp>
#include <godot_cpp/classes/physics_material.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/world_boundary_shape3d.hpp>

namespace godot_mujoco {

// Trimesh prisms reach this far behind their faces: deeper than any contact penetration, thin enough not to
// poke out of walls (D64).
static constexpr double TRIMESH_THICKNESS = 0.1;
static constexpr size_t TRIMESH_MANY_PIECES = 4000;

enum class GodotRole {
	NONE,
	STATIC, // shared static geometry
	MIRROR, // moving body, mirrored as a mocap body
};

static GodotRole role_of(Node *n) {
	if (Object::cast_to<AnimatableBody3D>(n) || Object::cast_to<CharacterBody3D>(n) || Object::cast_to<RigidBody3D>(n)) {
		return GodotRole::MIRROR;
	}
	if (Object::cast_to<StaticBody3D>(n)) {
		return GodotRole::STATIC;
	}
	return GodotRole::NONE;
}

bool is_shareable_type(Node *p_node) {
	return role_of(p_node) != GodotRole::NONE;
}

static int shape_count(CollisionObject3D *b) {
	int n = 0;
	for (int i = 0; i < b->get_child_count(); i++) {
		CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(b->get_child(i));
		if (cs && !cs->is_disabled() && cs->get_shape().is_valid()) {
			n++;
		}
	}
	return n;
}

bool static_watch_changed(const StaticWatch &w) {
	CollisionObject3D *b = Object::cast_to<CollisionObject3D>(ObjectDB::get_instance(w.body));
	if (!b || !b->is_inside_tree()) {
		return true;
	}
	return (w.check_transform && !b->get_global_transform().is_equal_approx(w.xform)) || b->get_collision_layer() != w.layer ||
			b->get_collision_mask() != w.mask || shape_count(b) != w.shape_count;
}

// Rotation whose z axis is p_z (for planes).
static Basis basis_with_z(const Vector3 &p_z) {
	Vector3 z = p_z.normalized();
	Vector3 x = Math::abs(z.x) < 0.9f ? Vector3(1, 0, 0) : Vector3(0, 1, 0);
	Vector3 y = z.cross(x).normalized();
	x = y.cross(z).normalized();
	return Basis(x, y, z);
}

static void set_pose(mjsGeom *g, const Vector3 &p_pos, const Basis &p_rot) {
	vec_to_mj(p_pos, g->pos);
	quat_to_mj(p_rot.orthonormalized().get_rotation_quaternion(), g->quat);
}

struct ShapeContext {
	mjSpec *spec;
	mjsBody *body;
	uint32_t layer, mask;
	double friction;
	ObjectID owner;
	double bounce;
	bool allow_world_only; // height maps and planes: static geometry only
	GodotShareResult *r;
};

// One Godot shape as MuJoCo geoms on ctx.body, at t relative to that body (SPEC §6.4 mapping).
static void add_shape(ShapeContext &ctx, const Ref<Shape3D> &shape, const Transform3D &t, const String &name, const String &where) {
	GodotShareResult &r = *ctx.r;
	Vector3 s = t.basis.get_scale();
	bool uniform = Math::abs(s.x - s.y) <= 1e-4 * Math::abs(s.x) && Math::abs(s.x - s.z) <= 1e-4 * Math::abs(s.x);
	double us = s.x;
	Basis rot = t.basis.orthonormalized();
	auto add_geom = [&]() {
		mjsGeom *g = mjs_addGeom(ctx.body, nullptr);
		mjs_setName(g->element, name.utf8().get_data());
		g->contype = (int)ctx.layer;
		g->conaffinity = (int)ctx.mask;
		g->friction[0] = ctx.friction;
		set_spec_geom_bounce(g, ctx.bounce);
		g->group = 5;
		r.geoms.push_back({ name, ctx.owner });
		return g;
	};
	auto add_mesh_geom = [&](const std::vector<float> &v) {
		mjsMesh *m = mjs_addMesh(ctx.spec, nullptr);
		String mesh_name = name + String("/mesh");
		mjs_setName(m->element, mesh_name.utf8().get_data());
		mjs_setFloat(m->uservert, v.data(), (int)v.size());
		mjsGeom *g = add_geom();
		g->type = mjGEOM_MESH;
		mjs_setString(g->meshname, mesh_name.utf8().get_data());
		set_pose(g, t.origin, Basis());
	};
	// Primitives' axis is Godot's Y, MuJoCo's Z: rotate -90 degrees about X (z -> y).
	const Basis z_to_y = Basis(Vector3(1, 0, 0), -Math::PI / 2.0);
	if (BoxShape3D *box = Object::cast_to<BoxShape3D>(shape.ptr())) {
		if (!uniform) {
			// Non-uniform scale: as a convex mesh of the box corners.
			Vector3 h = box->get_size() * 0.5f;
			std::vector<float> v;
			for (int k = 0; k < 8; k++) {
				Vector3 p = t.basis.xform(Vector3(k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z));
				v.insert(v.end(), { p.x, p.y, p.z });
			}
			add_mesh_geom(v);
			return;
		}
		mjsGeom *g = add_geom();
		g->type = mjGEOM_BOX;
		Vector3 h = box->get_size() * 0.5f * us;
		g->size[0] = h.x;
		g->size[1] = h.y;
		g->size[2] = h.z;
		set_pose(g, t.origin, rot);
	} else if (SphereShape3D *sp = Object::cast_to<SphereShape3D>(shape.ptr())) {
		if (!uniform) {
			r.warnings.push_back("non-uniformly scaled sphere " + where + " skipped");
			return;
		}
		mjsGeom *g = add_geom();
		g->type = mjGEOM_SPHERE;
		g->size[0] = sp->get_radius() * us;
		set_pose(g, t.origin, rot);
	} else if (CapsuleShape3D *cap = Object::cast_to<CapsuleShape3D>(shape.ptr())) {
		if (!uniform) {
			r.warnings.push_back("non-uniformly scaled capsule " + where + " skipped");
			return;
		}
		mjsGeom *g = add_geom();
		g->type = mjGEOM_CAPSULE;
		g->size[0] = cap->get_radius() * us;
		g->size[1] = MAX(0.0, cap->get_height() * 0.5 - cap->get_radius()) * us; // Godot's height includes the caps
		set_pose(g, t.origin, rot * z_to_y);
	} else if (CylinderShape3D *cyl = Object::cast_to<CylinderShape3D>(shape.ptr())) {
		if (!uniform) {
			r.warnings.push_back("non-uniformly scaled cylinder " + where + " skipped");
			return;
		}
		mjsGeom *g = add_geom();
		g->type = mjGEOM_CYLINDER;
		g->size[0] = cyl->get_radius() * us;
		g->size[1] = cyl->get_height() * 0.5 * us;
		set_pose(g, t.origin, rot * z_to_y);
	} else if (ConvexPolygonShape3D *cv = Object::cast_to<ConvexPolygonShape3D>(shape.ptr())) {
		PackedVector3Array pts = cv->get_points();
		if (pts.size() < 4) {
			r.warnings.push_back("convex shape " + where + " has fewer than 4 points; skipped");
			return;
		}
		std::vector<float> v;
		v.reserve(pts.size() * 3);
		for (const Vector3 &p0 : pts) {
			Vector3 p = t.basis.xform(p0); // scale (also non-uniform) and rotation baked in
			v.insert(v.end(), { p.x, p.y, p.z });
		}
		add_mesh_geom(v);
	} else if (HeightMapShape3D *hm = Object::cast_to<HeightMapShape3D>(shape.ptr())) {
		if (!ctx.allow_world_only) {
			r.warnings.push_back("height map " + where + " on a moving body isn't mirrored (static geometry only)");
			return;
		}
		int W = hm->get_map_width();
		int D = hm->get_map_depth();
		PackedFloat32Array data = hm->get_map_data();
		if (W < 2 || D < 2 || data.size() != W * D) {
			r.warnings.push_back("height map " + where + " is empty; skipped");
			return;
		}
		float lo = data[0], hi = data[0];
		for (float h : data) {
			lo = MIN(lo, h);
			hi = MAX(hi, h);
		}
		// Geom frame: x = Godot x, y = Godot -z, z = Godot y. MuJoCo's row 0 lies at -y, which is
		// Godot's last row (+z). MuJoCo normalizes elevations to [0, 1] and scales by size[2].
		std::vector<float> elev(W * D);
		for (int row = 0; row < D; row++) {
			for (int col = 0; col < W; col++) {
				elev[row * W + col] = data[(D - 1 - row) * W + col];
			}
		}
		mjsHField *hf = mjs_addHField(ctx.spec);
		String hf_name = name + String("/hfield");
		mjs_setName(hf->element, hf_name.utf8().get_data());
		hf->nrow = D;
		hf->ncol = W;
		hf->size[0] = (W - 1) * 0.5 * s.x;
		hf->size[1] = (D - 1) * 0.5 * s.z;
		hf->size[2] = MAX((double)(hi - lo) * s.y, 1e-6);
		hf->size[3] = MAX(0.1, hf->size[2] * 0.1);
		mjs_setFloat(hf->userdata, elev.data(), (int)elev.size());
		mjsGeom *g = add_geom();
		g->type = mjGEOM_HFIELD;
		mjs_setString(g->hfieldname, hf_name.utf8().get_data());
		Basis frame(rot.xform(Vector3(1, 0, 0)), rot.xform(Vector3(0, 0, -1)), rot.xform(Vector3(0, 1, 0)));
		set_pose(g, t.xform(Vector3(0, lo, 0)), frame);
	} else if (WorldBoundaryShape3D *wb = Object::cast_to<WorldBoundaryShape3D>(shape.ptr())) {
		if (!ctx.allow_world_only) {
			r.warnings.push_back("world boundary " + where + " on a moving body isn't mirrored (static geometry only)");
			return;
		}
		Plane pl = wb->get_plane();
		Vector3 n = rot.xform(pl.normal).normalized();
		mjsGeom *g = add_geom();
		g->type = mjGEOM_PLANE;
		g->size[0] = g->size[1] = 0; // infinite
		g->size[2] = 1;
		set_pose(g, t.xform(pl.normal * pl.d), basis_with_z(n));
	} else if (ConcavePolygonShape3D *cc = Object::cast_to<ConcavePolygonShape3D>(shape.ptr())) {
		// A triangle mesh: convex prisms behind its faces, coplanar neighbours merged (D64).
		std::shared_ptr<const TrimeshPieces> tp = trimesh_pieces(cc, t.basis, TRIMESH_THICKNESS);
		for (size_t k = 0; k < tp->pieces.size(); k++) {
			mjsMesh *m = mjs_addMesh(ctx.spec, nullptr);
			String mesh_name = vformat("%s/mesh%d", name, (int64_t)k);
			mjs_setName(m->element, mesh_name.utf8().get_data());
			mjs_setFloat(m->uservert, tp->pieces[k].data(), (int)tp->pieces[k].size());
			mjsGeom *g = mjs_addGeom(ctx.body, nullptr);
			String geom_name = vformat("%s/%d", name, (int64_t)k);
			mjs_setName(g->element, geom_name.utf8().get_data());
			g->contype = (int)ctx.layer;
			g->conaffinity = (int)ctx.mask;
			g->friction[0] = ctx.friction;
			set_spec_geom_bounce(g, ctx.bounce);
			g->group = 5;
			g->type = mjGEOM_MESH;
			mjs_setString(g->meshname, mesh_name.utf8().get_data());
			set_pose(g, t.origin, Basis());
			r.geoms.push_back({ geom_name, ctx.owner });
		}
		if (tp->pieces.size() > TRIMESH_MANY_PIECES) {
			r.warnings.push_back(vformat("concave shape %s became %d MuJoCo pieces (from %d triangles), which costs simulation time "
										 "every step; consider share_radius, a simpler collision mesh, or convex decomposition",
					where, (int64_t)tp->pieces.size(), (int64_t)tp->triangles));
		}
	} else {
		r.warnings.push_back(String(shape->get_class()) + " " + where + " has no MuJoCo equivalent; skipped");
	}
}

void add_godot_shapes(mjSpec *p_spec, mjsBody *p_body, const std::vector<ShapeDesc> &p_shapes, const String &p_prefix, PackedStringArray &r_warnings) {
	GodotShareResult r;
	ShapeContext ctx{ p_spec, p_body, 0, 0, 1.0, ObjectID(), 0.0, false, &r };
	for (size_t i = 0; i < p_shapes.size(); i++) {
		if (p_shapes[i].shape.is_valid()) {
			add_shape(ctx, p_shapes[i].shape, p_shapes[i].local, vformat("%s/%d", p_prefix, (int64_t)i), vformat("shape %d of an exact adoption slot", (int64_t)i));
		}
	}
	r_warnings.append_array(r.warnings);
}

void share_godot_bodies(mjSpec *p_spec, Node *p_root, uint64_t p_world_id, const GodotShareSettings &p_settings, GodotShareResult &r) {
	if (!p_root) {
		return;
	}
	mjsBody *world = mjs_findBody(p_spec, "world");
	// Shared static geometry goes on its own jointless body, welded to the world like the world body
	// (mirrors still ignore it), so coupling spares can exclude it without excluding the static
	// geoms of the MuJoCo models themselves (DECISIONS.md D55).
	mjsBody *statics = nullptr;
	std::vector<Node *> stack = { p_root };
	int counter = 0;
	while (!stack.empty()) {
		Node *n = stack.back();
		stack.pop_back();
		for (int i = 0; i < n->get_child_count(); i++) {
			stack.push_back(n->get_child(i));
		}
		GodotRole role = role_of(n);
		CollisionObject3D *co = Object::cast_to<CollisionObject3D>(n);
		if (role == GodotRole::NONE || !co || !co->is_inside_tree()) {
			continue;
		}
		Ref<World3D> w = co->get_world_3d();
		if (w.is_null() || (uint64_t)w->get_instance_id() != p_world_id) {
			continue;
		}
		uint32_t layer = co->get_collision_layer();
		if (role == GodotRole::STATIC && (!p_settings.share_static || !(layer & p_settings.share_layers))) {
			continue;
		}
		if (role == GodotRole::MIRROR && !(layer & p_settings.mirror_layers)) {
			continue;
		}
		if (role == GodotRole::MIRROR && std::find(p_settings.skip.begin(), p_settings.skip.end(), ObjectID(co->get_instance_id())) != p_settings.skip.end()) {
			continue; // adopted: simulated by MuJoCo (SPEC §7.5)
		}
		StaticWatch watch;
		watch.body = ObjectID(co->get_instance_id());
		watch.xform = co->get_global_transform();
		watch.layer = layer;
		watch.mask = co->get_collision_mask();
		watch.shape_count = shape_count(co);
		watch.check_transform = role == GodotRole::STATIC;
		r.watched.push_back(watch);

		double friction = 1.0, bounce = 0.0;
		if (StaticBody3D *sb = Object::cast_to<StaticBody3D>(co)) {
			if (sb->get_physics_material_override().is_valid()) {
				friction = sb->get_physics_material_override()->get_friction();
				bounce = sb->get_physics_material_override()->get_bounce();
			}
		} else if (RigidBody3D *rb = Object::cast_to<RigidBody3D>(co)) {
			if (rb->get_physics_material_override().is_valid()) {
				friction = rb->get_physics_material_override()->get_friction();
				bounce = rb->get_physics_material_override()->get_bounce();
			}
		}
		if (role == GodotRole::STATIC && !statics) {
			statics = mjs_addBody(world, nullptr);
			mjs_setName(statics->element, "__static");
		}
		ShapeContext ctx{ p_spec, role == GodotRole::STATIC ? statics : world, layer, co->get_collision_mask(), friction, ObjectID(co->get_instance_id()), bounce, role == GodotRole::STATIC, &r };
		Transform3D body_inv;
		String prefix;
		if (role == GodotRole::MIRROR) {
			// A mocap body: a jointless child of the world, whose pose the world sets every substep.
			mjsBody *mb = mjs_addBody(world, nullptr);
			mb->mocap = 1;
			String body_name = vformat("__mirror/%d/%s", counter++, co->get_name());
			mjs_setName(mb->element, body_name.utf8().get_data());
			Frame f = Frame::from_transform(co->get_global_transform());
			mju_copy3(mb->pos, f.pos);
			mju_copy4(mb->quat, f.quat);
			ctx.body = mb;
			body_inv = co->get_global_transform().orthonormalized().affine_inverse();
			prefix = body_name;
			MirrorRecord mr;
			mr.node = ObjectID(co->get_instance_id());
			mr.rid = co->get_rid();
			mr.body_name = body_name;
			r.mirrors.push_back(mr);
		} else {
			prefix = vformat("__static/%d/%s", counter++, co->get_name());
		}
		for (int i = 0; i < co->get_child_count(); i++) {
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(co->get_child(i));
			if (!cs || cs->is_disabled() || cs->get_shape().is_null()) {
				continue;
			}
			Ref<Shape3D> shape = cs->get_shape();
			Transform3D t = cs->get_global_transform();
			if (role == GodotRole::STATIC && p_settings.share_radius > 0) {
				bool near = false;
				for (const Vector3 &c : p_settings.centers) {
					near = near || c.distance_to(t.origin) <= p_settings.share_radius;
				}
				if (!near && !Object::cast_to<WorldBoundaryShape3D>(shape.ptr()) && !Object::cast_to<HeightMapShape3D>(shape.ptr())) {
					continue;
				}
			}
			if (role == GodotRole::MIRROR) {
				t = body_inv * t; // relative to the mocap body
			}
			r.shapes.push_back(ObjectID(shape->get_instance_id()));
			add_shape(ctx, shape, t, vformat("%s/%d", prefix, i), vformat("'%s' (shape %d of '%s')", cs->get_name(), i, co->get_name()));
		}
		if (role == GodotRole::MIRROR && !mjs_firstChild(ctx.body, mjOBJ_GEOM, 0)) {
			// A mirror without representable shapes: drop it.
			mjs_delete(p_spec, ctx.body->element);
			r.mirrors.pop_back();
		}
	}
}

} // namespace godot_mujoco
