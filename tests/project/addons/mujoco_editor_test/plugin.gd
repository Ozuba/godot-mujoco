# SPEC §9.3 editor behaviour, checked inside the real (headless) editor. Active only when the
# editor is started with `-- --editor-test=<out.json>`; the runner does that.
@tool
extends EditorPlugin

var out_path := ""

func _enter_tree() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--editor-test="):
			out_path = a.trim_prefix("--editor-test=")
	if out_path != "":
		_run.call_deferred()

func _wait(seconds: float) -> void:
	var end := Time.get_ticks_msec() + int(seconds * 1000)
	while Time.get_ticks_msec() < end:
		await get_tree().process_frame

func _visual_nodes(inst: Node) -> int:
	var n := 0
	for c in inst.get_children(true):
		if c.name == "_MujocoVisuals":
			n += c.get_child_count()
	return n

func _run() -> void:
	await _wait(1.0)
	EditorInterface.open_scene_from_path("res://tests/editor_scene.tscn")
	await _wait(2.0)
	var root := EditorInterface.get_edited_scene_root()
	var r := {}
	var ok := true
	if root == null:
		_finish(false, {"error": "scene did not open"})
		return
	var world: MujocoWorld = root.get_node("MujocoWorld")
	var arm: MujocoModel3D = root.get_node("Arm")
	var hand: MujocoAttachment3D = root.get_node("Arm/Hand")

	# Compiles in the editor and builds visuals.
	var s: Dictionary = world.get_stats()
	r["compiled_instances"] = s.get("instances", 0)
	r["visual_nodes"] = _visual_nodes(arm)
	ok = ok and r["compiled_instances"] == 1 and r["visual_nodes"] > 0

	# The initial state is the keyframe (joint4 = -1.57079 in "home"), and attachments snap to it.
	r["joint4_initial"] = arm.joint("joint4").position
	ok = ok and absf(r["joint4_initial"] + 1.57079) < 1e-9
	var hand_pose: Transform3D = arm.body("hand").global_transform
	r["attachment_snap_error"] = hand.global_transform.origin.distance_to(hand_pose.origin)
	ok = ok and r["attachment_snap_error"] < 1e-5

	# Never steps.
	var t0: float = world.get_sim_time()
	var q0: PackedFloat64Array = arm.get_qpos()
	await _wait(1.0)
	r["sim_time_after_1s"] = world.get_sim_time()
	r["qpos_unchanged"] = arm.get_qpos() == q0
	r["ticks"] = world.get_stats()["ticks"]
	ok = ok and r["sim_time_after_1s"] == t0 and r["qpos_unchanged"] and r["ticks"] == 0

	# Handles are read-only (the write logs an error and changes nothing).
	arm.joint("joint1").position = 1.0
	arm.set_ctrl(PackedFloat64Array([0, 0, 0, 0, 0, 0, 0, 0]))
	r["write_ignored"] = absf(arm.joint("joint1").position - q0[0]) < 1e-12 and arm.get_ctrl() != PackedFloat64Array([0, 0, 0, 0, 0, 0, 0, 0])
	ok = ok and r["write_ignored"]

	# Recompiles are debounced: 20 changes in quick succession give one recompile.
	var rec0: int = world.get_stats()["recompiles"]
	for i in 20:
		arm.set("joint/joint1/damping", 1.0 + i)
		await get_tree().process_frame
	await _wait(1.0)
	r["recompiles_for_20_edits"] = int(world.get_stats()["recompiles"]) - rec0
	ok = ok and r["recompiles_for_20_edits"] == 1

	# pose/ and control/ properties set the initial state, applied without recompiling (SPEC 5.2).
	rec0 = world.get_stats()["recompiles"]
	arm.set("pose/joint1", 0.5)
	arm.set("control/actuator1", 0.25)
	await _wait(0.4)
	r["pose_property_applied"] = absf(arm.joint("joint1").position - 0.5) < 1e-12 and arm.initial_joint_positions.get("joint1") == 0.5
	r["control_property_stored"] = arm.initial_controls.get("actuator1") == 0.25 and absf(arm.actuator("actuator1").control - 0.25) < 1e-12
	r["pose_property_hint"] = arm.get_property_list().filter(func(p): return p.name == "pose/joint1")[0].hint_string
	r["recompiles_for_pose"] = int(world.get_stats()["recompiles"]) - rec0
	ok = ok and r["pose_property_applied"] and r["control_property_stored"] and r["recompiles_for_pose"] == 0
	arm.initial_joint_positions = {}
	arm.initial_controls = {}

	# Moving a welded instance in the editor updates its pose without recompiling.
	rec0 = world.get_stats()["recompiles"]
	arm.position = Vector3(0.5, 0, 0)
	await _wait(0.6)
	r["base_follows_move"] = arm.body("link0").global_transform.origin.distance_to(Vector3(0.5, 0, 0)) < 1e-5
	r["recompiles_for_move"] = int(world.get_stats()["recompiles"]) - rec0
	ok = ok and r["base_follows_move"] and r["recompiles_for_move"] == 0
	arm.position = Vector3.ZERO
	await _wait(0.6)

	# The inspector shows the model's body tree and its buttons (SPEC 9.1).
	EditorInterface.inspect_object(arm)
	await _wait(0.5)
	var found := {"reimport": false, "save": false, "tree_items": 0}
	var stack: Array[Node] = [EditorInterface.get_inspector()]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is Button and n.text == "Reimport model":
			found["reimport"] = true
		elif n is Button and n.text == "Save as MJCF...":
			found["save"] = true
		elif n is Tree and n.get_root():
			var count := 0
			var it: TreeItem = n.get_root().get_first_child()
			while it:
				count += 1
				it = it.get_next_in_tree()
			found["tree_items"] = maxi(found["tree_items"], count)
		for c in n.get_children(true):
			stack.append(c)
	r["inspector"] = found
	ok = ok and found["reimport"] and found["save"] and found["tree_items"] >= 10
	var save_err: int = arm.model.save_mjcf("user://saved_model/panda.mjcf")
	r["save_mjcf"] = save_err == OK and FileAccess.file_exists("user://saved_model/panda.mjcf")
	ok = ok and r["save_mjcf"]

	# Nothing generated is saved: packing the edited scene keeps only the authored nodes.
	var ps := PackedScene.new()
	ps.pack(root)
	var path := "user://editor_scene_saved.tscn"
	ResourceSaver.save(ps, path)
	var text := FileAccess.get_file_as_string(path)
	r["saved_node_count"] = ps.get_state().get_node_count()
	r["saved_has_generated"] = text.contains("_MujocoVisuals") or text.contains("MeshInstance3D")
	ok = ok and r["saved_node_count"] == 4 and not r["saved_has_generated"]
	_finish(ok, r)

func _finish(passed: bool, data: Dictionary) -> void:
	data["test"] = "editor"
	data["passed"] = passed
	var f := FileAccess.open(out_path, FileAccess.WRITE)
	f.store_line(JSON.stringify(data))
	f.close()
	print("RESULT " + JSON.stringify(data))
	get_tree().quit(0 if passed else 1)
