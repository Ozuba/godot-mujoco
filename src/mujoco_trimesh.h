// Concave triangle meshes (ConcavePolygonShape3D) as MuJoCo geoms (DECISIONS.md D64). MuJoCo collides a mesh as
// its convex hull, so a trimesh becomes convex prisms: coplanar neighbouring triangles are merged into convex
// polygons, and each polygon is extruded behind its face. The surface is exact; floors and walls collapse to a
// few pieces.
#pragma once

#include <godot_cpp/classes/concave_polygon_shape3d.hpp>
#include <godot_cpp/variant/basis.hpp>

#include <memory>
#include <vector>

namespace godot_mujoco {

using namespace godot;

struct TrimeshPieces {
	std::vector<std::vector<float>> pieces; // vertex lists (x, y, z, ...), each a convex prism
	int triangles = 0;
};

// The prisms of p_shape's faces transformed by p_basis (rotation and scale), extruded p_thickness behind each
// face. Cached per shape, basis and face data, so recompiles don't redo the work.
std::shared_ptr<const TrimeshPieces> trimesh_pieces(const Ref<ConcavePolygonShape3D> &p_shape, const Basis &p_basis, double p_thickness);

// Same, from raw faces (three vertices per triangle), uncached. For tests and tools.
TrimeshPieces trimesh_pieces_from_faces(const PackedVector3Array &p_faces, const Basis &p_basis, double p_thickness);

} // namespace godot_mujoco
