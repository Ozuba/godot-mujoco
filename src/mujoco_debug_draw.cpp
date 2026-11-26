// Debug draw (SPEC §5.5 debug_draw, §9.1): lines for geoms, collision geoms, contacts, contact
// forces, centers of mass, joint axes, interaction volumes, adopted bodies, body frames and sites,
// in one ImmediateMesh under the MujocoWorld node. Works at runtime and in the editor.
#include "mujoco_model_3d.h"
#include "mujoco_world.h"
#include "mujoco_world_state.h"

#include <godot_cpp/classes/immediate_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>

#include <algorithm>
#include <vector>

namespace godot_mujoco {

namespace {

struct Lines {
	ImmediateMesh *mesh = nullptr;
	PackedVector3Array *out = nullptr; // instead of the mesh: segment end points (editor gizmos)
	int count = 0;
	void line(const Vector3 &a, const Vector3 &b, const Color &c) {
		if (out) {
			out->push_back(a);
			out->push_back(b);
			count++;
			return;
		}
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

// Unique edges of a mesh: its faces, or for collision its convex hull (MuJoCo collides meshes as
// their hull), from mesh_graph. Pairs of vertex ids relative to mesh_vertadr.
std::vector<int> mesh_edges(const mjModel *m, int mid, bool hull) {
	std::vector<int> faces;
	int gadr = m->mesh_graphadr[mid];
	if (hull && gadr >= 0) {
		const int *graph = m->mesh_graph + gadr;
		int numvert = graph[0], numface = graph[1];
		const int *face = graph + 2 + numvert + numvert + (numvert + 3 * numface);
		faces.assign(face, face + 3 * numface);
	} else {
		const int *face = m->mesh_face + 3 * m->mesh_faceadr[mid];
		faces.assign(face, face + 3 * m->mesh_facenum[mid]);
	}
	std::vector<int64_t> keys;
	keys.reserve(faces.size());
	for (size_t f = 0; f + 2 < faces.size(); f += 3) {
		for (int k = 0; k < 3; k++) {
			int a = faces[f + k], b = faces[f + (k + 1) % 3];
			keys.push_back(((int64_t)MIN(a, b) << 32) | (int64_t)MAX(a, b));
		}
	}
	std::sort(keys.begin(), keys.end());
	keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
	std::vector<int> out;
	out.reserve(2 * keys.size());
	for (int64_t k : keys) {
		out.push_back((int)(k >> 32));
		out.push_back((int)(k & 0xffffffff));
	}
	return out;
}

void draw_geom(Lines &L, const mjModel *m, const mjData *d, int g, const Color &c, std::vector<std::vector<int>> *edges = nullptr) {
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
		case mjGEOM_MESH: {
			int mid = m->geom_dataid[g];
			if (mid < 0 || !edges) {
				break;
			}
			if ((*edges)[mid].empty()) {
				(*edges)[mid] = mesh_edges(m, mid, m->geom_contype[g] || m->geom_conaffinity[g]);
			}
			const std::vector<int> &e = (*edges)[mid];
			const float *v = m->mesh_vert + 3 * m->mesh_vertadr[mid];
			for (size_t k = 0; k + 1 < e.size(); k += 2) {
				const float *a = v + 3 * e[k], *b = v + 3 * e[k + 1];
				L.line(t.xform(Vector3(a[0], a[1], a[2])), t.xform(Vector3(b[0], b[1], b[2])), c);
			}
		} break;
		case mjGEOM_HFIELD: {
			int h = m->geom_dataid[g];
			if (h < 0) {
				break;
			}
			int nr = m->hfield_nrow[h], nc = m->hfield_ncol[h];
			const mjtNum *hs = m->hfield_size + 4 * h;
			const float *data = m->hfield_data + m->hfield_adr[h];
			auto P = [&](int r, int cc) {
				return t.xform(Vector3((real_t)(hs[0] * (2.0 * cc / (nc - 1) - 1.0)), (real_t)(hs[1] * (2.0 * r / (nr - 1) - 1.0)), (real_t)(data[r * nc + cc] * hs[2])));
			};
			// At most about 48 lines each way; every grid point along each drawn line.
			int sr = MAX(1, (nr + 47) / 48), sc = MAX(1, (nc + 47) / 48);
			for (int r = 0; r < nr; r += (r + sr < nr || r == nr - 1) ? sr : (nr - 1 - r)) {
				for (int cc = 0; cc + 1 < nc; cc++) {
					L.line(P(r, cc), P(r, cc + 1), c);
				}
				if (r == nr - 1) {
					break;
				}
			}
			for (int cc = 0; cc < nc; cc += (cc + sc < nc || cc == nc - 1) ? sc : (nc - 1 - cc)) {
				for (int r = 0; r + 1 < nr; r++) {
					L.line(P(r, cc), P(r + 1, cc), c);
				}
				if (cc == nc - 1) {
					break;
				}
			}
		} break;
		default: {
			// SDFs: their bounding box.
			const mjtNum *a = m->geom_aabb + 6 * g;
			L.box(t * Transform3D(Basis(), Vector3(a[0], a[1], a[2])), Vector3(a[3], a[4], a[5]), c);
		} break;
	}
}

} // namespace

void geom_wire_lines(const mjModel *m, const mjData *d, int p_geom, PackedVector3Array &r_lines) {
	Lines L;
	L.out = &r_lines;
	std::vector<std::vector<int>> edges(m->nmesh);
	draw_geom(L, m, d, p_geom, Color(), &edges);
}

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
	if (debug_edges_generation != generation) {
		debug_edges_generation = generation;
		for (int k = 0; k < 2; k++) {
			debug_mesh_edges[k].assign(m->nmesh, std::vector<int>());
		}
		// Flex vertex and node bodies (one per vertex, each with three slide joints): internal to
		// the flex, drawn as the flex's edges instead of as bodies and joints (D73).
		debug_flex_body.assign(m->nbody, 0);
		for (int v = 0; v < m->nflexvert; v++) {
			if (m->flex_vertbodyid[v] > 0) {
				debug_flex_body[m->flex_vertbodyid[v]] = 1;
			}
		}
		for (int n = 0; n < m->nflexnode; n++) {
			if (m->flex_nodebodyid[n] > 0) {
				debug_flex_body[m->flex_nodebodyid[n]] = 1;
			}
		}
	}
	auto flex_body = [&](int b) { return b > 0 && b < (int)debug_flex_body.size() && debug_flex_body[b]; };
	// Flexes as their edges (from the vertex positions), like geoms: collision color when they collide.
	for (int f = 0; f < m->nflex; f++) {
		bool collides = m->flex_contype[f] || m->flex_conaffinity[f];
		if (!((flags & MujocoWorld::DEBUG_COLLISION_GEOMS) && collides) && !((flags & MujocoWorld::DEBUG_GEOMS) && !collides)) {
			continue;
		}
		Color c = collides ? Color(1.0, 0.55, 0.1) : Color(0.6, 0.8, 1.0, 0.6);
		const mjtNum *xp = d->flexvert_xpos + 3 * m->flex_vertadr[f];
		const int *e = m->flex_edge + 2 * m->flex_edgeadr[f];
		for (int k = 0; k < m->flex_edgenum[f]; k++) {
			L.line(vec_from_mj(xp + 3 * e[2 * k]), vec_from_mj(xp + 3 * e[2 * k + 1]), c);
		}
	}
	using F = MujocoWorld;
	for (int g = 0; g < m->ngeom; g++) {
		bool collides = m->geom_contype[g] || m->geom_conaffinity[g];
		bool parked = m->body_mocapid[m->geom_bodyid[g]] >= 0 && d->mocap_pos[3 * m->body_mocapid[m->geom_bodyid[g]] + 1] < -1000;
		if (parked || d->geom_xpos[3 * g + 1] < -1000) {
			continue; // pool spares
		}
		if ((flags & F::DEBUG_COLLISION_GEOMS) && collides) {
			draw_geom(L, m, d, g, Color(1.0, 0.55, 0.1), &debug_mesh_edges[1]);
		} else if ((flags & F::DEBUG_GEOMS) && !collides) {
			draw_geom(L, m, d, g, Color(0.6, 0.8, 1.0, 0.6), &debug_mesh_edges[0]);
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
		if (d->xpos[3 * b + 1] < -1000 || flex_body(b)) {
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
			if (m->jnt_type[j] == mjJNT_FREE || flex_body(m->jnt_bodyid[j])) {
				continue;
			}
			Vector3 a = vec_from_mj(d->xanchor + 3 * j);
			Vector3 ax = vec_from_mj(d->xaxis + 3 * j);
			L.line(a - ax * 0.06, a + ax * 0.06, Color(1, 1, 0.2));
			if (!m->jnt_limited[j] || (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE)) {
				continue;
			}
			// Limits (D71): an arc from the lower to the upper limit with the current angle as a
			// spoke, or for slide joints the travel along the axis with the current position.
			double q = d->qpos[m->jnt_qposadr[j]];
			double lo = m->jnt_range[2 * j], hi = m->jnt_range[2 * j + 1];
			const Color lim(1, 0.5, 0.1), cur(1, 1, 1);
			if (m->jnt_type[j] == mjJNT_SLIDE) {
				Vector3 lo_p = a + ax * (real_t)(lo - q), hi_p = a + ax * (real_t)(hi - q);
				L.line(lo_p, hi_p, lim);
				Vector3 side = ax.cross(Math::abs(ax.x) < 0.9 ? Vector3(1, 0, 0) : Vector3(0, 1, 0)).normalized() * 0.015f;
				L.line(lo_p - side, lo_p + side, lim);
				L.line(hi_p - side, hi_p + side, lim);
				L.line(a - side * 2, a + side * 2, cur);
				continue;
			}
			// A direction fixed in the child body, perpendicular to the axis: the spoke at angle q.
			Basis cb = basis_from_mat(d->xmat + 9 * m->jnt_bodyid[j]);
			Vector3 ref;
			real_t best = -1;
			for (int k = 0; k < 3; k++) {
				Vector3 c = cb.get_column(k);
				Vector3 perp = c - ax * c.dot(ax);
				if (perp.length() > best) {
					best = perp.length();
					ref = perp;
				}
			}
			ref.normalize();
			const real_t r = 0.05f;
			// Angle zero is the spoke rotated back by q; the arc spans [lo, hi] from there.
			Vector3 zero = ref.rotated(ax, (real_t)-q);
			int segs = MAX(2, (int)Math::ceil(24 * (hi - lo) / Math::TAU));
			Vector3 prev = a + zero.rotated(ax, (real_t)lo) * r;
			L.line(a, prev, lim);
			for (int k = 1; k <= segs; k++) {
				Vector3 pnt = a + zero.rotated(ax, (real_t)(lo + (hi - lo) * k / segs)) * r;
				L.line(prev, pnt, lim);
				prev = pnt;
			}
			L.line(a, prev, lim);
			L.line(a, a + ref * (r * 1.2f), cur);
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
				draw_geom(L, m, d, g, Color(0.2, 1, 0.2), &debug_mesh_edges[1]);
			}
		}
	}
	if (L.count == 0) {
		L.line(Vector3(), Vector3(), Color(0, 0, 0, 0)); // an empty surface isn't allowed
	}
	mesh->surface_end();
}

} // namespace godot_mujoco
