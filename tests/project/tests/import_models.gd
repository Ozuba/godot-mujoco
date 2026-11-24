# Stage 2/3 gate (headless part): the imported Menagerie arm, quadruped and Collada URDF load,
# validate, build their visuals, and simulate.
extends TestCase

var insts := {}
var world: MujocoWorld
var ticks := 0

func _ready() -> void:
	world = MujocoWorld.new()
	add_child(world)
	for key in ModelsCommon.MODELS:
		var info: Dictionary = ModelsCommon.MODELS[key]
		var model = load(info["path"])
		if not model is MujocoModel:
			finish(false, {"error": "could not load " + info["path"]})
			return
		var err: String = model.validate()
		if err != "":
			finish(false, {"error": key + ": " + err})
			return
		var inst := MujocoModel3D.new()
		inst.name = key
		inst.model = model
		inst.keyframe = info["keyframe"]
		inst.position = info["pos"]
		add_child(inst)
		insts[key] = inst

func _physics_process(_d: float) -> void:
	ticks += 1
	if ticks < 120:
		return
	var data := {}
	var ok := true
	for key in insts:
		var inst: MujocoModel3D = insts[key]
		var v := ModelsCommon.count_visuals(inst)
		var q := inst.get_qpos()
		var entry := {"nq": q.size(), "finite": ModelsCommon.all_finite(q), "files": inst.model.files.size(),
			"bodies": inst.model.get_body_names().size()}
		entry.merge(v)
		data[key] = entry
		ok = ok and entry["finite"] and (v["mesh_nodes"] + v["godot_scene_visuals"]) > 0
	data["collada_scene_visuals"] = data["collada_arm"]["godot_scene_visuals"]
	ok = ok and data["collada_arm"]["godot_scene_visuals"] == 3
	# Per-face cube textures (cubefiles) are read into the file set (DECISIONS.md D14).
	var cube = load("res://models/cube_texture/cube_texture.mjcf")
	data["cubefiles_import"] = cube is MujocoModel and cube.validate() == "" and cube.files.size() == 6
	ok = ok and data["cubefiles_import"]
	data["sim_time"] = world.get_sim_time()
	finish(ok, data)
