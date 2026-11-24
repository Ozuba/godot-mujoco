// Debug draw (SPEC §5.5 debug_draw, §9.1): lines for geoms, collision geoms, contacts, contact
// forces, centers of mass, joint axes, interaction volumes, adopted bodies, body frames and sites,
// in one ImmediateMesh under the MujocoWorld node. Works at runtime and in the editor.
#include "mujoco_model_3d.h"
#include "mujoco_world.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/immediate_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>

namespace godot_mujoco {

namespace {

struct Lines {
	ImmediateMesh *mesh;
	int count = 0;
	void line(const Vector3 &a, const Vector3 &b, const Color &c) {
		mesh->surface_set_color(c);
		mesh->surface_add_vertex(a);
		mesh->surface_set_color(c);
		mesh->surface_add_vertex(b);
		count++;
	}
	void circle(const Transform3D &t, double r, const Color &c, int axis = 2, int segments = 24) {
		Vector3 prev;
		for (int i = 0; i <= segments; i++) {
			double a = Math::TAU * i / segments;
			Vector3 p;
			p[(axis + 1) % 3] = r * cos(a);
			p[(axis + 2) % 3] = r * sin(a);
			Vector3 w = t.xform(p);
			if (i > 0) {
				line(prev, w, c);
			}
			prev = w;
		}
	}
	void box(const Transform3D &t, const Vector3 &h, const Color &c) {
		Vector3 v[8];
		for (int k = 0; k < 8; k++) {
			v[k] = t.xform(Vector3(k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z));
		}
		static const int e[12][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
		for (const auto &k : e) {
			line(v[k[0]], v[k[1]], c);
		}
	}
	void sphere(const Transform3D &t, double r, const Color &c) {
		for (int axis = 0; axis < 3; axis++) {
			circle(t, r, c, axis);
		}
	}
	void cross(const Vector3 &p, double s, const Color &c) {
		line(p - Vector3(s, 0, 0), p + Vector3(s, 0, 0), c);
		line(p - Vector3(0, s, 0), p + Vector3(0, s, 0), c);
		line(p - Vector3(0, 0, s), p + Vector3(0, 0, s), c);
	}
	void frame(const Transform3D &t, double s) {
		line(t.origin, t.xform(Vector3(s, 0, 0)), Color(1, 0.2, 0.2));
		line(t.origin, t.xform(Vector3(0, s, 0)), Color(0.2, 1, 0.2));
		line(t.origin, t.xform(Vector3(0, 0, s)), Color(0.3, 0.5, 1));
	}
};

void draw_geom(Lines &L, const mjModel *m, const mjData *d, int g, const Color &c) {
	Transform3D t = xform_from_mat(d->geom_xpos + 3 * g, d->geom_xmat + 9 * g);
	const mjtNum *s = m->geom_size + 3 * g;
	switch (m->geom_type[g]) {
		case mjGEOM_SPHERE:
			L.sphere(t, s[0], c);
			break;
		case mjGEOM_ELLIPSOID: {
			Transform3D ts = t;
			ts.basis = ts.basis * Basis().scaled(Vector3(s[0], s[1], s[2]));
			L.sphere(ts, 1.0, c);
		} break;
		case mjGEOM_CAPSULE:
		case mjGEOM_CYLINDER: {
			for (double z : { -s[1], s[1] }) {
				Transform3D tc = t * Transform3D(Basis(), Vector3(0, 0, z));
				L.circle(tc, s[0], c);
			}
			for (int k = 0; k < 4; k++) {
				double a = Math::TAU * k / 4;
				Vector3 o(s[0] * cos(a), s[0] * sin(a), 0);
				L.line(t.xform(o + Vector3(0, 0, -s[1])), t.xform(o + Vector3(0, 0, s[1])), c);
			}
			if (m->geom_type[g] == mjGEOM_CAPSULE) {
				L.sphere(t * Transform3D(Basis(), Vector3(0, 0, s[1])), s[0], c);
				L.sphere(t * Transform3D(Basis(), Vector3(0, 0, -s[1])), s[0], c);
			}
		} break;
		case mjGEOM_BOX:
			L.box(t, Vector3(s[0], s[1], s[2]), c);
			break;
		case mjGEOM_PLANE: {
			double sx = s[0] > 0 ? s[0] : 2.0, sy = s[1] > 0 ? s[1] : 2.0;
			for (int i = -4; i <= 4; i++) {
				L.line(t.xform(Vector3(-sx, sy * i / 4.0, 0)), t.xform(Vector3(sx, sy * i / 4.0, 0)), c);
				L.line(t.xform(Vector3(sx * i / 4.0, -sy, 0)), t.xform(Vector3(sx * i / 4.0, sy, 0)), c);
			}
		} break;
		default: {
			// Meshes and height fields: their bounding box.
			const mjtNum *a = m->geom_aabb + 6 * g;
			L.box(t * Transform3D(Basis(), Vector3(a[0], a[1], a[2])), Vector3(a[3], a[4], a[5]), c);
		} break;
	}
}

} // namespace

void MujocoWorldState::update_debug_draw() {
	if (!world_node) {
		return;
	}
	int flags = world_node->get_debug_draw();
	MeshInstance3D *mi = world_node->_debug_mesh_instance(flags != 0);
	if (!mi) {
		return;
	}
	Ref<ImmediateMesh> mesh = mi->get_mesh();
	mesh->clear_surfaces();
	if (flags == 0 || !m || !d) {
		return;
	}
	mesh->surface_begin(Mesh::PRIMITIVE_LINES);
	Lines L{ mesh.ptr() };
	using F = MujocoWorld;
	for (int g = 0; g < m->ngeom; g++) {
		bool collides = m->geom_contype[g] || m->geom_conaffinity[g];
		bool parked = m->body_mocapid[m->geom_bodyid[g]] >= 0 && d->mocap_pos[3 * m->body_mocapid[m->geom_bodyid[g]] + 1] < -1000;
		if (parked || d->geom_xpos[3 * g + 1] < -1000) {
			continue; // pool spares
		}
		if ((flags & F::DEBUG_COLLISION_GEOMS) && collides) {
			draw_geom(L, m, d, g, Color(1.0, 0.55, 0.1));
		} else if ((flags & F::DEBUG_GEOMS) && !collides) {
			draw_geom(L, m, d, g, Color(0.6, 0.8, 1.0, 0.6));
		}
	}
	if (flags & (F::DEBUG_CONTACTS | F::DEBUG_CONTACT_FORCES)) {
		for (int64_t i = 0; i < d->ncon; i++) {
			const mjContact &c = d->contact[i];
			Vector3 p = vec_from_mj(c.pos);
			Vector3 n = vec_from_mj(c.frame);
			if (flags & F::DEBUG_CONTACTS) {
				L.cross(p, 0.01, Color(1, 0.1, 0.1));
				L.line(p, p + n * 0.05, Color(1, 1, 0.1));
			}
			if (flags & F::DEBUG_CONTACT_FORCES) {
				mjtNum f[6], fw[3];
				mj_contactForce(m, d, (int)i, f);
				mju_mulMatTVec3(fw, c.frame, f);
				L.line(p, p + vec_from_mj(fw) * 0.01, Color(1, 0.3, 1)); // 1 cm per newton
			}
		}
	}
	for (int b = 1; b < m->nbody; b++) {
		if (d->xpos[3 * b + 1] < -1000) {
			continue;
		}
		if (flags & F::DEBUG_CENTERS_OF_MASS) {
			L.cross(vec_from_mj(d->xipos + 3 * b), 0.02, Color(0.2, 1, 0.4));
		}
		if (flags & F::DEBUG_BODY_FRAMES) {
			L.frame(xform_from_mat(d->xpos + 3 * b, d->xmat + 9 * b), 0.05);
		}
	}
	if (flags & F::DEBUG_JOINT_AXES) {
		for (int j = 0; j < m->njnt; j++) {
			if (m->jnt_type[j] == mjJNT_FREE) {
				continue;
			}
			Vector3 a = vec_from_mj(d->xanchor + 3 * j);
			Vector3 ax = vec_from_mj(d->xaxis + 3 * j);
			L.line(a - ax * 0.06, a + ax * 0.06, Color(1, 1, 0.2));
		}
	}
	if (flags & F::DEBUG_SITES) {
		for (int s = 0; s < m->nsite; s++) {
			L.frame(xform_from_mat(d->site_xpos + 3 * s, d->site_xmat + 9 * s), 0.03);
		}
	}
	if (flags & F::DEBUG_INTERACTION_VOLUMES) {
		for (const InstanceBinding &bi : bindings) {
			if (!bi.node || bi.node->get_interaction_radius() <= 0) {
				continue;
			}
			for (int64_t rb = 1; rb < bi.ref->nbody; rb++) {
				int wb = bi.body[rb];
				if (wb <= 0) {
					continue;
				}
				double radius = -1;
				for (int g = m->body_geomadr[wb]; g >= 0 && g < m->body_geomadr[wb] + m->body_geomnum[wb]; g++) {
					if (m->geom_contype[g] || m->geom_conaffinity[g]) {
						mjtNum dv[3];
						mju_sub3(dv, d->geom_xpos + 3 * g, d->xpos + 3 * wb);
						radius = MAX(radius, mju_norm3(dv) + m->geom_rbound[g]);
					}
				}
				if (radius > 0) {
					L.sphere(Transform3D(Basis(), vec_from_mj(d->xpos + 3 * wb)), radius + bi.node->get_interaction_radius(), Color(0.3, 0.9, 0.9, 0.5));
				}
			}
		}
	}
	if (flags & F::DEBUG_ADOPTED_BODIES) {
		for (const Adopted &a : adopted) {
			int b = adopt_slots[a.slot].body;
			for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
				draw_geom(L, m, d, g, Color(0.2, 1, 0.2));
			}
		}
	}
	if (L.count == 0) {
		L.line(Vector3(), Vector3(), Color(0, 0, 0, 0)); // an empty surface isn't allowed
	}
	mesh->surface_end();
}

} // namespace godot_mujoco
