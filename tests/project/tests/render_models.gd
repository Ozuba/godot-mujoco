# Stage 2/3 gate (rendering part, needs a display): the three models render with their visuals.
# Saves a screenshot to --png and checks that the models cover a reasonable part of the image.
extends TestCase

const BG := Color(0.55, 0.65, 0.8)
var frames := 0
var cam: Camera3D

func _ready() -> void:
	var env := WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = BG
	env.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.environment.ambient_light_color = Color(0.5, 0.5, 0.5)
	add_child(env)
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50, -30, 0)
	sun.shadow_enabled = true
	add_child(sun)
	cam = Camera3D.new()
	add_child(cam)
	var pos: Vector3 = Vector3(arg("cx", "0.2").to_float(), arg("cy", "1.3").to_float(), arg("cz", "2.6").to_float())
	cam.look_at_from_position(pos, Vector3(0.2, 0.35, 0), Vector3.UP)
	cam.fov = 60
	if arg("debug", "0") == "1":
		var w := MujocoWorld.new()
		w.debug_draw = 1023 & ~1 # everything but visual geoms
		add_child(w)
	for key in ModelsCommon.MODELS:
		var info: Dictionary = ModelsCommon.MODELS[key]
		var inst := MujocoModel3D.new()
		inst.name = key
		inst.model = load(info["path"])
		inst.keyframe = info["keyframe"]
		inst.position = info["pos"]
		if key == "panda":
			inst.interaction_radius = 0.05
		add_child(inst)

func _process(_d: float) -> void:
	frames += 1
	if frames != int(arg("frames", "30")):
		return
	var img := get_viewport().get_texture().get_image()
	var png := arg("png", "user://render.png")
	img.save_png(png)
	var covered := 0
	var total := 0
	for y in range(0, img.get_height(), 4):
		for x in range(0, img.get_width(), 4):
			total += 1
			var c := img.get_pixel(x, y)
			if absf(c.r - BG.r) + absf(c.g - BG.g) + absf(c.b - BG.b) > 0.08:
				covered += 1
	var frac := covered / float(total)
	finish(frac > 0.05, {"png": ProjectSettings.globalize_path(png), "coverage": frac, "size": [img.get_width(), img.get_height()]})
