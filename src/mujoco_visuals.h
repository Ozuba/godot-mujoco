// Godot meshes and materials built from a compiled mjModel (SPEC §8).
#pragma once

#include "mujoco_model.h"

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

namespace godot_mujoco {

using namespace godot;

struct VisualMeshCache {
	HashMap<String, Ref<Material>> materials;
	HashMap<String, Ref<Texture2D>> textures;
};

// Mesh for a geom, plus a transform applied after the geom pose (primitive axis conventions,
// ellipsoid scale). Returns null for geom types that aren't drawn. Mesh assets are cached on
// the model, shared by its instances (keyed by the name without instance prefix).
Ref<Mesh> visual_mesh_for_geom(const mjModel *m, int geom, const String &p_prefix, MujocoModel *p_model, Transform3D &r_extra);

Ref<Material> visual_material_for_geom(const mjModel *m, int geom, const String &p_prefix, VisualMeshCache &cache);

// The top surface of a height field as a triangle list in its geom's frame, with Godot's clockwise
// front faces: two triangles per grid cell, split along the (row, col)-(row+1, col+1) diagonal.
// Used for the visual mesh, Godot proxies and debug draw (DECISIONS.md D66).
PackedVector3Array hfield_faces(const mjModel *m, int p_hfield);

// A material from MuJoCo rgba and an optional material id (flex, tendons, skins).
Ref<Material> visual_material_for(const mjModel *m, int p_matid, const float *p_rgba, bool p_double_sided, VisualMeshCache &cache);

// Deforming geometry, rebuilt every tick in world coordinates as triangle lists with Godot's
// clockwise front faces (D67). Each returns false when there's nothing to draw.
// Flex: dim 2 its elements (cloth), dim 3 its boundary shell, dim 1 tubes along its elements.
bool flex_triangles(const mjModel *m, const mjData *d, int p_flex, PackedVector3Array &r_verts, PackedVector3Array *r_normals);
// Spatial tendon: tubes of tendon_width between its path points.
bool tendon_triangles(const mjModel *m, const mjData *d, int p_tendon, PackedVector3Array &r_verts, PackedVector3Array &r_normals);
// Skin: vertices blended from their bones' poses (as MuJoCo's mjv_updateSkin), inflated along normals.
bool skin_triangles(const mjModel *m, const mjData *d, int p_skin, PackedVector3Array &r_verts, PackedVector3Array &r_normals, PackedVector2Array &r_uvs);

// A geom's wireframe in world coordinates, as debug draw shows it (segment end point pairs).
void geom_wire_lines(const mjModel *m, const mjData *d, int p_geom, PackedVector3Array &r_lines);

} // namespace godot_mujoco
