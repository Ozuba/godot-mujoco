#include "mujoco_visuals.h"

#include "mj_util.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/box_mesh.hpp>
#include <godot_cpp/classes/capsule_mesh.hpp>
#include <godot_cpp/classes/cylinder_mesh.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/image_texture.hpp>
#include <godot_cpp/classes/plane_mesh.hpp>
#include <godot_cpp/classes/sphere_mesh.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

#include <vector>

namespace godot_mujoco {

static String strip_prefix(const String &p_name, const String &p_prefix) {
	return p_name.begins_with(p_prefix) ? p_name.substr(p_prefix.length()) : p_name;
}

static Ref<ArrayMesh> build_mesh(const mjModel *m, int id) {
	int vadr = m->mesh_vertadr[id];
	int fadr = m->mesh_faceadr[id];
	int fnum = m->mesh_facenum[id];
	int nadr = m->mesh_normaladr[id];
	int tadr = m->mesh_texcoordadr[id];
	PackedVector3Array verts, normals;
	PackedVector2Array uvs;
	verts.resize(fnum * 3);
	normals.resize(fnum * 3);
	if (tadr >= 0) {
		uvs.resize(fnum * 3);
	}
	// MuJoCo faces are counter-clockwise seen from outside; Godot's front faces are clockwise.
	static const int order[3] = { 0, 2, 1 };
	for (int f = 0; f < fnum; f++) {
		for (int k = 0; k < 3; k++) {
			int c = 3 * (fadr + f) + order[k];
			const float *v = m->mesh_vert + 3 * (vadr + m->mesh_face[c]);
			const float *n = m->mesh_normal + 3 * (nadr + m->mesh_facenormal[c]);
			verts.set(3 * f + k, Vector3(v[0], v[1], v[2]));
			normals.set(3 * f + k, Vector3(n[0], n[1], n[2]));
			if (tadr >= 0) {
				const float *t = m->mesh_texcoord + 2 * (tadr + m->mesh_facetexcoord[c]);
				uvs.set(3 * f + k, Vector2(t[0], t[1]));
			}
		}
	}
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = verts;
	arrays[Mesh::ARRAY_NORMAL] = normals;
	if (tadr >= 0) {
		arrays[Mesh::ARRAY_TEX_UV] = uvs;
	}
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	return mesh;
}

PackedVector3Array hfield_faces(const mjModel *m, int h) {
	PackedVector3Array out;
	int nr = m->hfield_nrow[h], nc = m->hfield_ncol[h];
	if (nr < 2 || nc < 2) {
		return out;
	}
	const mjtNum *s = m->hfield_size + 4 * h;
	const float *data = m->hfield_data + m->hfield_adr[h];
	// MuJoCo: x spans [-size0, size0] over the columns, y [-size1, size1] over the rows (row 0 at -y),
	// elevation = data (normalized to [0, 1] by the compiler) * size2.
	auto P = [&](int r, int c) {
		return Vector3((real_t)(s[0] * (2.0 * c / (nc - 1) - 1.0)), (real_t)(s[1] * (2.0 * r / (nr - 1) - 1.0)), (real_t)(data[r * nc + c] * s[2]));
	};
	out.resize((int64_t)(nr - 1) * (nc - 1) * 6);
	Vector3 *w = out.ptrw();
	int64_t k = 0;
	for (int r = 0; r < nr - 1; r++) {
		for (int c = 0; c < nc - 1; c++) {
			Vector3 a = P(r, c), b = P(r, c + 1), cc = P(r + 1, c + 1), dd = P(r + 1, c);
			// Seen from +z, (a, b, cc) and (a, cc, dd) are counter-clockwise; Godot fronts are clockwise.
			w[k++] = a;
			w[k++] = cc;
			w[k++] = b;
			w[k++] = a;
			w[k++] = dd;
			w[k++] = cc;
		}
	}
	return out;
}

static Ref<ArrayMesh> build_hfield_mesh(const mjModel *m, int h) {
	int nr = m->hfield_nrow[h], nc = m->hfield_ncol[h];
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	if (nr < 2 || nc < 2) {
		return mesh;
	}
	const mjtNum *s = m->hfield_size + 4 * h;
	const float *data = m->hfield_data + m->hfield_adr[h];
	PackedVector3Array verts, normals;
	PackedVector2Array uvs;
	PackedInt32Array idx;
	verts.resize((int64_t)nr * nc);
	normals.resize((int64_t)nr * nc);
	uvs.resize((int64_t)nr * nc);
	double dx = 2.0 * s[0] / (nc - 1), dy = 2.0 * s[1] / (nr - 1);
	auto Z = [&](int r, int c) { return (double)data[CLAMP(r, 0, nr - 1) * nc + CLAMP(c, 0, nc - 1)] * s[2]; };
	for (int r = 0; r < nr; r++) {
		for (int c = 0; c < nc; c++) {
			int i = r * nc + c;
			verts.set(i, Vector3((real_t)(-s[0] + c * dx), (real_t)(-s[1] + r * dy), (real_t)Z(r, c)));
			// Central differences: normal = (-dz/dx, -dz/dy, 1).
			double gx = (Z(r, c + 1) - Z(r, c - 1)) / ((MIN(c + 1, nc - 1) - MAX(c - 1, 0)) * dx);
			double gy = (Z(r + 1, c) - Z(r - 1, c)) / ((MIN(r + 1, nr - 1) - MAX(r - 1, 0)) * dy);
			normals.set(i, Vector3((real_t)-gx, (real_t)-gy, 1).normalized());
			uvs.set(i, Vector2((real_t)c / (nc - 1), 1.0f - (real_t)r / (nr - 1)));
		}
	}
	idx.resize((int64_t)(nr - 1) * (nc - 1) * 6);
	int64_t k = 0;
	for (int r = 0; r < nr - 1; r++) {
		for (int c = 0; c < nc - 1; c++) {
			int a = r * nc + c, b = a + 1, dd = a + nc, cc = dd + 1;
			int32_t *w = idx.ptrw();
			w[k++] = a;
			w[k++] = cc;
			w[k++] = b;
			w[k++] = a;
			w[k++] = dd;
			w[k++] = cc;
		}
	}
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = verts;
	arrays[Mesh::ARRAY_NORMAL] = normals;
	arrays[Mesh::ARRAY_TEX_UV] = uvs;
	arrays[Mesh::ARRAY_INDEX] = idx;
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	return mesh;
}

Ref<Mesh> visual_mesh_for_geom(const mjModel *m, int g, const String &p_prefix, MujocoModel *p_model, Transform3D &r_extra) {
	const mjtNum *s = m->geom_size + 3 * g;
	// MuJoCo's capsules, cylinders and planes use the Z axis; Godot's primitive meshes use Y.
	const Basis y_to_z = Basis(Vector3(1, 0, 0), Math::PI / 2.0);
	r_extra = Transform3D();
	switch (m->geom_type[g]) {
		case mjGEOM_PLANE: {
			Ref<PlaneMesh> p;
			p.instantiate();
			double sx = s[0] > 0 ? s[0] : 50.0;
			double sy = s[1] > 0 ? s[1] : 50.0;
			p->set_size(Vector2(2 * sx, 2 * sy));
			r_extra.basis = y_to_z;
			return p;
		}
		case mjGEOM_SPHERE: {
			Ref<SphereMesh> p;
			p.instantiate();
			p->set_radius(s[0]);
			p->set_height(2 * s[0]);
			return p;
		}
		case mjGEOM_ELLIPSOID: {
			Ref<SphereMesh> p;
			p.instantiate();
			p->set_radius(1.0);
			p->set_height(2.0);
			r_extra.basis = Basis().scaled(Vector3(s[0], s[1], s[2]));
			return p;
		}
		case mjGEOM_CAPSULE: {
			Ref<CapsuleMesh> p;
			p.instantiate();
			p->set_radius(s[0]);
			p->set_height(2 * s[1] + 2 * s[0]);
			r_extra.basis = y_to_z;
			return p;
		}
		case mjGEOM_CYLINDER: {
			Ref<CylinderMesh> p;
			p.instantiate();
			p->set_top_radius(s[0]);
			p->set_bottom_radius(s[0]);
			p->set_height(2 * s[1]);
			r_extra.basis = y_to_z;
			return p;
		}
		case mjGEOM_BOX: {
			Ref<BoxMesh> p;
			p.instantiate();
			p->set_size(Vector3(2 * s[0], 2 * s[1], 2 * s[2]));
			return p;
		}
		case mjGEOM_MESH: {
			int id = m->geom_dataid[g];
			if (id < 0) {
				return Ref<Mesh>();
			}
			String key = strip_prefix(mj_name(m, mjOBJ_MESH, id), p_prefix);
			HashMap<String, Ref<ArrayMesh>> &cache = p_model->get_visual_mesh_cache();
			if (key.is_empty()) {
				return build_mesh(m, id);
			}
			if (!cache.has(key)) {
				cache[key] = build_mesh(m, id);
			}
			return cache[key];
		}
		case mjGEOM_HFIELD: {
			int id = m->geom_dataid[g];
			if (id < 0) {
				return Ref<Mesh>();
			}
			String key = "hfield:" + strip_prefix(mj_name(m, mjOBJ_HFIELD, id), p_prefix);
			HashMap<String, Ref<ArrayMesh>> &cache = p_model->get_visual_mesh_cache();
			if (!cache.has(key)) {
				cache[key] = build_hfield_mesh(m, id);
			}
			return cache[key];
		}
		default:
			// SDFs aren't drawn; flexes, tendons and skins are drawn per instance (D67).
			return Ref<Mesh>();
	}
}

static Ref<Texture2D> build_texture(const mjModel *m, int t) {
	if (m->tex_type[t] != mjTEXTURE_2D || m->tex_adr[t] < 0) {
		return Ref<Texture2D>();
	}
	int w = m->tex_width[t];
	int h = m->tex_height[t];
	int c = m->tex_nchannel[t];
	if (c != 3 && c != 4) {
		return Ref<Texture2D>();
	}
	PackedByteArray data;
	data.resize((int64_t)w * h * c);
	memcpy(data.ptrw(), m->tex_data + m->tex_adr[t], data.size());
	Ref<Image> img = Image::create_from_data(w, h, false, c == 3 ? Image::FORMAT_RGB8 : Image::FORMAT_RGBA8, data);
	img->generate_mipmaps();
	return ImageTexture::create_from_image(img);
}

Ref<Material> visual_material_for_geom(const mjModel *m, int g, const String &p_prefix, VisualMeshCache &cache) {
	const float *grgba = m->geom_rgba + 4 * g;
	int mat = m->geom_matid[g];
	// A geom rgba that differs from the default (0.5, 0.5, 0.5, 1) takes precedence over the material.
	bool geom_color = !(grgba[0] == 0.5f && grgba[1] == 0.5f && grgba[2] == 0.5f && grgba[3] == 1.0f);
	const float *rgba = (mat >= 0 && !geom_color) ? m->mat_rgba + 4 * mat : grgba;
	String key = vformat("%d|%f,%f,%f,%f", mat, rgba[0], rgba[1], rgba[2], rgba[3]);
	if (m->geom_type[g] == mjGEOM_PLANE) {
		key += vformat("|plane%f,%f", m->geom_size[3 * g], m->geom_size[3 * g + 1]);
	}
	if (cache.materials.has(key)) {
		return cache.materials[key];
	}
	Ref<StandardMaterial3D> sm;
	sm.instantiate();
	sm->set_albedo(Color(rgba[0], rgba[1], rgba[2], rgba[3]));
	if (rgba[3] < 1.0f) {
		sm->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	}
	if (mat >= 0) {
		float specular = m->mat_specular[mat];
		float shininess = m->mat_shininess[mat];
		float reflectance = m->mat_reflectance[mat];
		sm->set_specular(specular);
		sm->set_roughness(1.0f - 0.8f * shininess);
		sm->set_metallic(reflectance * 0.5f);
		float emission = m->mat_emission[mat];
		if (emission > 0) {
			sm->set_feature(BaseMaterial3D::FEATURE_EMISSION, true);
			sm->set_emission(Color(rgba[0], rgba[1], rgba[2]));
			sm->set_emission_energy_multiplier(emission);
		}
		int tex = m->mat_texid[mat * mjNTEXROLE + mjTEXROLE_RGB];
		if (tex >= 0) {
			String tkey = strip_prefix(mj_name(m, mjOBJ_TEXTURE, tex), p_prefix) + vformat("#%d", tex);
			if (!cache.textures.has(tkey)) {
				cache.textures[tkey] = build_texture(m, tex);
			}
			Ref<Texture2D> t = cache.textures[tkey];
			if (t.is_valid()) {
				sm->set_texture(BaseMaterial3D::TEXTURE_ALBEDO, t);
				const float *rep = m->mat_texrepeat + 2 * mat;
				Vector2 scale(rep[0], rep[1]);
				if (m->mat_texuniform[mat] && m->geom_type[g] == mjGEOM_PLANE) {
					double sx = m->geom_size[3 * g] > 0 ? m->geom_size[3 * g] : 50.0;
					double sy = m->geom_size[3 * g + 1] > 0 ? m->geom_size[3 * g + 1] : 50.0;
					scale = Vector2(rep[0] * 2 * sx, rep[1] * 2 * sy);
				}
				sm->set_uv1_scale(Vector3(scale.x, scale.y, 1));
				sm->set_texture_filter(BaseMaterial3D::TEXTURE_FILTER_LINEAR_WITH_MIPMAPS_ANISOTROPIC);
			}
		}
	}
	cache.materials[key] = sm;
	return sm;
}

Ref<Material> visual_material_for(const mjModel *m, int mat, const float *p_rgba, bool p_double_sided, VisualMeshCache &cache) {
	const float *rgba = mat >= 0 ? m->mat_rgba + 4 * mat : p_rgba;
	String key = vformat("x%d|%f,%f,%f,%f|%d", mat, rgba[0], rgba[1], rgba[2], rgba[3], p_double_sided ? 1 : 0);
	if (cache.materials.has(key)) {
		return cache.materials[key];
	}
	Ref<StandardMaterial3D> sm;
	sm.instantiate();
	sm->set_albedo(Color(rgba[0], rgba[1], rgba[2], rgba[3]));
	if (rgba[3] < 1.0f) {
		sm->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	}
	if (p_double_sided) {
		sm->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
	}
	if (mat >= 0) {
		sm->set_specular(m->mat_specular[mat]);
		sm->set_roughness(1.0f - 0.8f * m->mat_shininess[mat]);
		sm->set_metallic(m->mat_reflectance[mat] * 0.5f);
		int tex = m->mat_texid[mat * mjNTEXROLE + mjTEXROLE_RGB];
		if (tex >= 0) {
			String tkey = mj_name(m, mjOBJ_TEXTURE, tex) + vformat("#%d", tex);
			if (!cache.textures.has(tkey)) {
				cache.textures[tkey] = build_texture(m, tex);
			}
			Ref<Texture2D> t = cache.textures[tkey];
			if (t.is_valid()) {
				sm->set_texture(BaseMaterial3D::TEXTURE_ALBEDO, t);
				const float *rep = m->mat_texrepeat + 2 * mat;
				sm->set_uv1_scale(Vector3(rep[0], rep[1], 1));
			}
		}
	}
	cache.materials[key] = sm;
	return sm;
}

// ---------------------------------------------------------------------------------------------
// Deforming geometry (D67)

namespace {

// A tube of radius r from a to b, with smooth normals around it and caps closing it.
void add_tube(PackedVector3Array &v, PackedVector3Array *n, const Vector3 &a, const Vector3 &b, real_t r, int sides = 8) {
	Vector3 axis = b - a;
	real_t len = axis.length();
	if (len <= 1e-9 || r <= 0) {
		return;
	}
	axis /= len;
	Vector3 u = axis.cross(Math::abs(axis.x) < 0.9 ? Vector3(1, 0, 0) : Vector3(0, 1, 0)).normalized();
	Vector3 w = axis.cross(u);
	for (int i = 0; i < sides; i++) {
		real_t a0 = Math::TAU * i / sides, a1 = Math::TAU * (i + 1) / sides;
		Vector3 d0 = u * Math::cos(a0) + w * Math::sin(a0);
		Vector3 d1 = u * Math::cos(a1) + w * Math::sin(a1);
		Vector3 p00 = a + d0 * r, p01 = a + d1 * r, p10 = b + d0 * r, p11 = b + d1 * r;
		// Outward faces, counter-clockwise from outside: (p00, p01, p11), (p00, p11, p10); emitted clockwise.
		v.push_back(p00);
		v.push_back(p11);
		v.push_back(p01);
		v.push_back(p00);
		v.push_back(p10);
		v.push_back(p11);
		// Caps.
		v.push_back(a);
		v.push_back(p00);
		v.push_back(p01);
		v.push_back(b);
		v.push_back(p11);
		v.push_back(p10);
		if (n) {
			n->push_back(d0);
			n->push_back(d1);
			n->push_back(d1);
			n->push_back(d0);
			n->push_back(d0);
			n->push_back(d1);
			for (int k = 0; k < 3; k++) {
				n->push_back(-axis);
			}
			for (int k = 0; k < 3; k++) {
				n->push_back(axis);
			}
		}
	}
}

// Smooth normals for a clockwise triangle list: each vertex gets the area-weighted mean of the
// faces sharing its position index.
void smooth_normals(const PackedVector3Array &v, const std::vector<int> &ids, int count, PackedVector3Array &n) {
	std::vector<Vector3> acc(count);
	for (int64_t t = 0; t + 2 < v.size(); t += 3) {
		// Clockwise (a, c, b) from the front: the front normal is (b - a) x (c - a) with b = v[t + 2].
		Vector3 fn = (v[t + 2] - v[t]).cross(v[t + 1] - v[t]);
		for (int k = 0; k < 3; k++) {
			acc[ids[t + k]] += fn;
		}
	}
	n.resize(v.size());
	for (int64_t i = 0; i < v.size(); i++) {
		Vector3 a = acc[ids[i]];
		real_t len = a.length();
		n.set(i, len > 0 ? a / len : Vector3(0, 0, 1));
	}
}

} // namespace

bool flex_triangles(const mjModel *m, const mjData *d, int f, PackedVector3Array &r_verts, PackedVector3Array *r_normals) {
	r_verts.clear();
	if (r_normals) {
		r_normals->clear();
	}
	int dim = m->flex_dim[f];
	int vadr = m->flex_vertadr[f];
	const mjtNum *xp = d->flexvert_xpos;
	auto V = [&](int local) { return vec_from_mj(xp + 3 * (vadr + local)); };
	std::vector<int> ids;
	if (dim == 1) {
		real_t r = (real_t)MAX(m->flex_radius[f], 0.002);
		const int *e = m->flex_elem + m->flex_elemdataadr[f];
		for (int i = 0; i < m->flex_elemnum[f]; i++) {
			add_tube(r_verts, r_normals, V(e[2 * i]), V(e[2 * i + 1]), r);
		}
		return !r_verts.is_empty();
	}
	const int *tri = nullptr;
	int count = 0;
	if (dim == 2) {
		tri = m->flex_elem + m->flex_elemdataadr[f];
		count = m->flex_elemnum[f];
	} else if (dim == 3 && m->flex_shellnum[f] > 0) {
		tri = m->flex_shell + m->flex_shelldataadr[f];
		count = m->flex_shellnum[f];
	}
	if (!tri || count == 0) {
		return false;
	}
	r_verts.resize(3 * count);
	ids.resize(3 * count);
	Vector3 *w = r_verts.ptrw();
	for (int i = 0; i < count; i++) {
		// MuJoCo's order is counter-clockwise from the front; Godot's clockwise.
		static const int order[3] = { 0, 2, 1 };
		for (int k = 0; k < 3; k++) {
			int vid = tri[3 * i + order[k]];
			w[3 * i + k] = V(vid);
			ids[3 * i + k] = vid;
		}
	}
	if (r_normals) {
		if (m->flex_flatskin[f]) {
			r_normals->resize(r_verts.size());
			for (int64_t t = 0; t < r_verts.size(); t += 3) {
				Vector3 fn = (r_verts[t + 2] - r_verts[t]).cross(r_verts[t + 1] - r_verts[t]).normalized();
				for (int k = 0; k < 3; k++) {
					r_normals->set(t + k, fn);
				}
			}
		} else {
			smooth_normals(r_verts, ids, m->flex_vertnum[f], *r_normals);
		}
	}
	return true;
}

bool tendon_triangles(const mjModel *m, const mjData *d, int t, PackedVector3Array &r_verts, PackedVector3Array &r_normals) {
	r_verts.clear();
	r_normals.clear();
	int adr = d->ten_wrapadr[t], num = d->ten_wrapnum[t];
	real_t r = (real_t)m->tendon_width[t];
	for (int j = adr; j < adr + num - 1; j++) {
		if (d->wrap_obj[j] == -2 || d->wrap_obj[j + 1] == -2) {
			continue; // pulleys separate the branches of a tendon
		}
		add_tube(r_verts, &r_normals, vec_from_mj(d->wrap_xpos + 3 * j), vec_from_mj(d->wrap_xpos + 3 * (j + 1)), r);
	}
	return !r_verts.is_empty();
}

bool skin_triangles(const mjModel *m, const mjData *d, int s, PackedVector3Array &r_verts, PackedVector3Array &r_normals, PackedVector2Array &r_uvs) {
	r_verts.clear();
	r_normals.clear();
	r_uvs.clear();
	int vadr = m->skin_vertadr[s], vnum = m->skin_vertnum[s];
	int fnum = m->skin_facenum[s];
	if (vnum == 0 || fnum == 0) {
		return false;
	}
	std::vector<Vector3> pos(vnum);
	for (int b = m->skin_boneadr[s]; b < m->skin_boneadr[s] + m->skin_bonenum[s]; b++) {
		int body = m->skin_bonebodyid[b];
		// Bind pose inverse, then the body's current pose.
		const float *bp = m->skin_bonebindpos + 3 * b;
		const float *bq = m->skin_bonebindquat + 4 * b;
		Quaternion bind_inv = Quaternion(bq[1], bq[2], bq[3], bq[0]).normalized().inverse();
		Basis cur = basis_from_mat(d->xmat + 9 * body);
		Vector3 cur_pos = vec_from_mj(d->xpos + 3 * body);
		for (int k = m->skin_bonevertadr[b]; k < m->skin_bonevertadr[b] + m->skin_bonevertnum[b]; k++) {
			int vid = m->skin_bonevertid[k];
			const float *v = m->skin_vert + 3 * (vadr + vid);
			Vector3 local = bind_inv.xform(Vector3(v[0] - bp[0], v[1] - bp[1], v[2] - bp[2]));
			pos[vid] += (cur.xform(local) + cur_pos) * m->skin_bonevertweight[k];
		}
	}
	// Vertex normals, then inflation along them.
	const int *face = m->skin_face + 3 * m->skin_faceadr[s];
	std::vector<Vector3> nrm(vnum);
	for (int f = 0; f < fnum; f++) {
		const Vector3 &a = pos[face[3 * f]], &b = pos[face[3 * f + 1]], &c = pos[face[3 * f + 2]];
		Vector3 fn = (b - a).cross(c - a);
		for (int k = 0; k < 3; k++) {
			nrm[face[3 * f + k]] += fn;
		}
	}
	for (Vector3 &n : nrm) {
		real_t len = n.length();
		n = len > 0 ? n / len : Vector3(0, 0, 1);
	}
	float inflate = m->skin_inflate[s];
	if (inflate != 0) {
		for (int i = 0; i < vnum; i++) {
			pos[i] += nrm[i] * inflate;
		}
	}
	int tadr = m->skin_texcoordadr[s];
	r_verts.resize(3 * fnum);
	r_normals.resize(3 * fnum);
	if (tadr >= 0) {
		r_uvs.resize(3 * fnum);
	}
	static const int order[3] = { 0, 2, 1 };
	for (int f = 0; f < fnum; f++) {
		for (int k = 0; k < 3; k++) {
			int vid = face[3 * f + order[k]];
			r_verts.set(3 * f + k, pos[vid]);
			r_normals.set(3 * f + k, nrm[vid]);
			if (tadr >= 0) {
				const float *uv = m->skin_texcoord + 2 * (tadr + vid);
				r_uvs.set(3 * f + k, Vector2(uv[0], uv[1]));
			}
		}
	}
	return true;
}

} // namespace godot_mujoco
