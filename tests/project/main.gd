# Test entry point: `godot --headless --path tests/project -- --test=<name> [--out=<file>]`.
# Loads res://tests/<name>.gd, which extends TestCase, and adds it to the scene.
extends Node3D

func _ready() -> void:
	var args := {}
	for a in OS.get_cmdline_user_args():
		var kv := a.trim_prefix("--").split("=", true, 1)
		args[kv[0]] = kv[1] if kv.size() > 1 else ""
	var name: String = args.get("test", "")
	var script = load("res://tests/%s.gd" % name)
	if script == null or not script.can_instantiate():
		push_error("unknown test " + name)
		get_tree().quit(2)
		return
	var t: Node = script.new()
	t.name = name
	t.set_meta("args", args)
	add_child(t)
