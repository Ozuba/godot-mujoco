// Godot meshes and materials built from a compiled mjModel (SPEC §8).
#pragma once

#include "mujoco_model.h"

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/texture2d.hpp>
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

} // namespace godot_mujoco
