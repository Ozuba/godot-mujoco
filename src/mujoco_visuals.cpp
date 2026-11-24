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
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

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
		default:
			// Height fields, SDFs and flex are not drawn in M1.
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

} // namespace godot_mujoco
