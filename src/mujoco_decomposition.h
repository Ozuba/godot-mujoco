// Convex decomposition helper (SPEC §9.2): splits ConcavePolygonShape3Ds into convex pieces with
// Godot's V-HACD, so the same colliders serve Godot physics and MuJoCo.
#pragma once

#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/concave_polygon_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/mesh_convex_decomposition_settings.hpp>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/typed_array.hpp>

namespace godot_mujoco {

using namespace godot;

class MujocoConvexDecomposition : public RefCounted {
	GDCLASS(MujocoConvexDecomposition, RefCounted)

protected:
	static void _bind_methods();

public:
	static TypedArray<ConvexPolygonShape3D> decompose(const Ref<ConcavePolygonShape3D> &p_shape, const Ref<MeshConvexDecompositionSettings> &p_settings);
	// Replaces the node's concave shape with the first piece and adds sibling CollisionShape3Ds
	// (same transform and owner) for the others. Returns the number of pieces.
	static int decompose_collision_shape(CollisionShape3D *p_node, const Ref<MeshConvexDecompositionSettings> &p_settings);
	// Every concave CollisionShape3D under p_root (inclusive). Returns the number replaced.
	static int decompose_tree(Node *p_root, const Ref<MeshConvexDecompositionSettings> &p_settings);
};

} // namespace godot_mujoco
