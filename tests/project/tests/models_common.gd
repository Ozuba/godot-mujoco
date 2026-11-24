# Shared by the model tests and the demo: the three M1 test models and their placement.
class_name ModelsCommon

const MODELS := {
	"panda": {"path": "res://models/menagerie/franka_emika_panda/scene.mjcf", "keyframe": "home", "pos": Vector3(-1.2, 0, 0)},
	"go2": {"path": "res://models/menagerie/unitree_go2/scene.mjcf", "keyframe": "home", "pos": Vector3(0.3, 0, 0)},
	"collada_arm": {"path": "res://models/collada_arm/collada_arm.urdf", "keyframe": "", "pos": Vector3(1.6, 0, 0)},
}

static func count_visuals(inst: Node) -> Dictionary:
	var meshes := 0
	var scenes := 0
	for c in inst.get_children(true):
		if c.name == "_MujocoVisuals":
			for v in c.get_children():
				if v is MeshInstance3D:
					meshes += 1
				else:
					scenes += 1
	return {"mesh_nodes": meshes, "godot_scene_visuals": scenes}

static func all_finite(a: PackedFloat64Array) -> bool:
	for x in a:
		if is_nan(x) or is_inf(x):
			return false
	return true
