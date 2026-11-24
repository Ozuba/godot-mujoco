#include "mujoco_decomposition.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <vector>

namespace godot_mujoco {

TypedArray<ConvexPolygonShape3D> MujocoConvexDecomposition::decompose(const Ref<ConcavePolygonShape3D> &p_shape, const Ref<MeshConvexDecompositionSettings> &p_settings) {
	TypedArray<ConvexPolygonShape3D> out;
	ERR_FAIL_COND_V(p_shape.is_null(), out);
	PackedVector3Array faces = p_shape->get_faces();
	ERR_FAIL_COND_V_MSG(faces.size() < 3, out, "MujocoConvexDecomposition: the shape has no faces.");
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = faces;
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	// Godot's V-HACD is reachable through MeshInstance3D, which adds a StaticBody3D with the pieces.
	// Godot's default settings allow a single hull, which isn't a decomposition; without settings,
	// allow up to 32 pieces with a
	// strict concavity (DECISIONS.md D31).
	Ref<MeshConvexDecompositionSettings> settings = p_settings;
	if (settings.is_null()) {
		settings.instantiate();
		settings->set_max_convex_hulls(32);
		settings->set_max_concavity(0.001); // Godot's default (1.0) accepts any shape as one hull
		settings->set_resolution(100000);
	}
	MeshInstance3D *mi = memnew(MeshInstance3D);
	mi->set_mesh(mesh);
	mi->create_multiple_convex_collisions(settings);
	for (int i = 0; i < mi->get_child_count(); i++) {
		Node *body = mi->get_child(i);
		for (int j = 0; j < body->get_child_count(); j++) {
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(body->get_child(j));
			Ref<ConvexPolygonShape3D> piece = cs ? cs->get_shape() : Ref<Shape3D>();
			if (piece.is_valid()) {
				out.push_back(piece);
			}
		}
	}
	memdelete(mi);
	return out;
}

int MujocoConvexDecomposition::decompose_collision_shape(CollisionShape3D *p_node, const Ref<MeshConvexDecompositionSettings> &p_settings) {
	ERR_FAIL_NULL_V(p_node, 0);
	Ref<ConcavePolygonShape3D> concave = p_node->get_shape();
	ERR_FAIL_COND_V_MSG(concave.is_null(), 0, "MujocoConvexDecomposition: the node's shape isn't concave.");
	TypedArray<ConvexPolygonShape3D> pieces = decompose(concave, p_settings);
	ERR_FAIL_COND_V_MSG(pieces.is_empty(), 0, "MujocoConvexDecomposition: V-HACD returned no pieces.");
	p_node->set_shape(pieces[0]);
	Node *parent = p_node->get_parent();
	Node *after = p_node;
	for (int i = 1; i < pieces.size() && parent; i++) {
		CollisionShape3D *cs = memnew(CollisionShape3D);
		cs->set_name(String(p_node->get_name()) + "_" + itos(i));
		cs->set_shape(pieces[i]);
		cs->set_transform(p_node->get_transform());
		parent->add_child(cs, true);
		parent->move_child(cs, after->get_index() + 1);
		cs->set_owner(p_node->get_owner());
		after = cs;
	}
	return pieces.size();
}

int MujocoConvexDecomposition::decompose_tree(Node *p_root, const Ref<MeshConvexDecompositionSettings> &p_settings) {
	ERR_FAIL_NULL_V(p_root, 0);
	std::vector<CollisionShape3D *> found;
	std::vector<Node *> stack = { p_root };
	while (!stack.empty()) {
		Node *n = stack.back();
		stack.pop_back();
		if (CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(n)) {
			if (Object::cast_to<ConcavePolygonShape3D>(cs->get_shape().ptr())) {
				found.push_back(cs);
			}
		}
		for (int i = 0; i < n->get_child_count(); i++) {
			stack.push_back(n->get_child(i));
		}
	}
	int replaced = 0;
	for (CollisionShape3D *cs : found) {
		replaced += decompose_collision_shape(cs, p_settings) > 0 ? 1 : 0;
	}
	return replaced;
}

void MujocoConvexDecomposition::_bind_methods() {
	ClassDB::bind_static_method("MujocoConvexDecomposition", D_METHOD("decompose", "shape", "settings"), &MujocoConvexDecomposition::decompose, DEFVAL(Ref<MeshConvexDecompositionSettings>()));
	ClassDB::bind_static_method("MujocoConvexDecomposition", D_METHOD("decompose_collision_shape", "node", "settings"), &MujocoConvexDecomposition::decompose_collision_shape, DEFVAL(Ref<MeshConvexDecompositionSettings>()));
	ClassDB::bind_static_method("MujocoConvexDecomposition", D_METHOD("decompose_tree", "root", "settings"), &MujocoConvexDecomposition::decompose_tree, DEFVAL(Ref<MeshConvexDecompositionSettings>()));
}

} // namespace godot_mujoco
