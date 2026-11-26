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

	# Custom class icons (.gdextension [icons]): the scene dock doesn't show the stock Node icons.
	var theme := EditorInterface.get_editor_theme()
	var icons := {}
	var tstack: Array[Node] = [EditorInterface.get_base_control()]
	while not tstack.is_empty():
		var n: Node = tstack.pop_back()
		if n is Tree and n.get_root() and n.get_root().get_text(0) == root.name:
			var it: TreeItem = n.get_root()
			while it:
				if it.get_text(0) in ["MujocoWorld", "Arm", "Hand"] and it.get_icon(0):
					icons[it.get_text(0)] = it.get_icon(0)
				it = it.get_next_in_tree()
		for c in n.get_children(true):
			tstack.append(c)
	var custom := func(name: String, stock: String) -> bool:
		return icons.has(name) and icons[name].get_image().get_data() != theme.get_icon(stock, "EditorIcons").get_image().get_data()
	r["custom_icons"] = {"world": custom.call("MujocoWorld", "Node"), "model": custom.call("Arm", "Node3D"), "attachment": custom.call("Hand", "Node3D")}
	ok = ok and r["custom_icons"].values().all(func(v): return v)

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
	# Pressing "Reimport model" reloads the model in place while the world is bound to it.
	var rec_before: int = world.get_stats()["recompiles"]
	stack = [EditorInterface.get_inspector()]
	var pressed := false
	while not stack.is_empty() and not pressed:
		var n: Node = stack.pop_back()
		if n is Button and n.text == "Reimport model":
			n.pressed.emit()
			pressed = true
		for c in n.get_children(true):
			stack.append(c)
	await _wait(3.0)
	r["reimport_pressed"] = pressed
	r["recompiled_after_reimport"] = int(world.get_stats()["recompiles"]) > rec_before
	r["handles_after_reimport"] = absf(arm.joint("joint4").position + 1.57079) < 1e-9 and world.get_stats().get("instances", 0) == 1
	ok = ok and pressed and r["recompiled_after_reimport"] and r["handles_after_reimport"]
	ok = ok and found["reimport"] and found["save"] and found["tree_items"] >= 10
	var save_err: int = arm.model.save_mjcf("user://saved_model/panda.mjcf")
	r["save_mjcf"] = save_err == OK and FileAccess.file_exists("user://saved_model/panda.mjcf")
	ok = ok and r["save_mjcf"]

	# A model imported as an editable scene (SPEC revision 5 #20): real nodes, no generated visuals,
	# attachments that follow the bodies.
	var scene_res = load("res://models/menagerie/franka_emika_panda/panda_scene.mjcf")
	var sc := {"is_scene": scene_res is PackedScene}
	if scene_res is PackedScene:
		var inst: Node = scene_res.instantiate()
		sc["root_is_model"] = inst is MujocoModel3D
		var meshes := inst.find_children("*", "MeshInstance3D", true, false)
		var atts := inst.find_children("*", "MujocoAttachment3D", true, false)
		sc["mesh_instances"] = meshes.size()
		sc["attachments"] = atts.size()
		if inst is MujocoModel3D:
			sc["visuals_none"] = inst.visuals == MujocoModel3D.VISUALS_NONE
			inst.position = Vector3(0, 1, 0)
			root.add_child(inst)
			await _wait(1.0)
			sc["instances"] = world.get_stats().get("instances", 0)
			sc["generated_visuals"] = _visual_nodes(inst)
			var err := 0.0
			for a in atts:
				err = maxf(err, a.global_transform.origin.distance_to(inst.body(a.body).global_transform.origin))
			sc["attachment_error"] = err
			root.remove_child(inst)
		inst.free()
		await _wait(0.6)
	r["scene_import"] = sc
	ok = ok and sc.get("root_is_model", false) and sc.get("visuals_none", false) and sc.get("mesh_instances", 0) >= 10 \
		and sc.get("attachments", 0) >= 8 and sc.get("instances", 0) == 2 and sc.get("generated_visuals", 1) == 0 \
		and sc.get("attachment_error", 1.0) < 1e-5

	# Decomposition (SPEC 9.2): the scene import option, and the undoable tool.
	var dec := {}
	var u = load("res://models/decompose/u_shape.gltf")
	if u is PackedScene:
		var ui: Node = u.instantiate()
		dec["import_convex"] = _shape_count(ui, "ConvexPolygonShape3D")
		dec["import_concave"] = _shape_count(ui, "ConcavePolygonShape3D")
		var body := StaticBody3D.new()
		body.name = "ConcaveBody"
		root.add_child(body)
		body.owner = root
		var cs := CollisionShape3D.new()
		cs.name = "Shape"
		var concave := ConcavePolygonShape3D.new()
		var src: CollisionShape3D = null
		var faces := PackedVector3Array()
		for m in ui.find_children("*", "MeshInstance3D", true, false):
			faces = m.mesh.get_faces()
		if faces.is_empty():
			# -colonly drops the mesh: rebuild the faces from the generator's boxes.
			faces = _u_faces()
		concave.set_faces(faces)
		cs.shape = concave
		body.add_child(cs)
		cs.owner = root
		ui.free()
		EditorInterface.get_selection().clear()
		EditorInterface.get_selection().add_node(body)
		dec["tool_found"] = _press_tool("MuJoCo: Decompose Concave Collision Shapes")
		dec["after_tool"] = [_shape_count(body, "ConvexPolygonShape3D"), _shape_count(body, "ConcavePolygonShape3D")]
		var ur: UndoRedo = get_undo_redo().get_history_undo_redo(get_undo_redo().get_object_history_id(root))
		ur.undo()
		dec["after_undo"] = [_shape_count(body, "ConvexPolygonShape3D"), _shape_count(body, "ConcavePolygonShape3D")]
		ur.redo()
		dec["after_redo"] = [_shape_count(body, "ConvexPolygonShape3D"), _shape_count(body, "ConcavePolygonShape3D")]
		root.remove_child(body)
		body.free()
		await _wait(0.6)
	r["decomposition"] = dec
	ok = ok and dec.get("import_convex", 0) >= 2 and dec.get("import_concave", 1) == 0 and dec.get("tool_found", false) \
		and dec["after_tool"][0] >= 2 and dec["after_tool"][1] == 0 and dec["after_undo"] == [0, 1] \
		and dec["after_redo"] == dec["after_tool"]

	# Configuration warnings (D75): the world's compile problems show on the node, as the warning
	# button on its row in the Scene dock.
	var cw := {}
	cw["clean"] = _dock_warning("Arm")
	arm.set("joint/no_such_joint/damping", 2.0)
	await _wait(1.0)
	cw["bad_override"] = _dock_warning("Arm")
	arm.overrides = {}
	await _wait(1.0)
	cw["cleared"] = _dock_warning("Arm")
	var empty := MujocoModel3D.new()
	empty.name = "EmptyModel"
	root.add_child(empty)
	empty.owner = root
	await _wait(0.5)
	cw["no_model"] = _dock_warning("EmptyModel")
	root.remove_child(empty)
	empty.free()
	await _wait(0.3)
	r["warnings"] = cw
	ok = ok and cw["clean"] == "" and "no_such_joint" in cw["bad_override"] and cw["cleared"] == "" and "Set a model" in cw["no_model"]

	# Dropping a model file into the 3D viewport creates a MujocoModel3D there, undoably (D75). Godot's
	# own drag and drop: a drag started with force_drag, then a release over the viewport.
	var dr := {}
	EditorInterface.set_main_screen_editor("3D")
	await _wait(0.3)
	var drops := EditorInterface.get_base_control().find_children("*", "MujocoViewportDrop", true, false)
	dr["overlays"] = drops.size()
	var overlay: Control = null
	for d in drops:
		if d.is_visible_in_tree() and d.size.x > 10:
			overlay = d
	if overlay:
		EditorInterface.get_selection().clear()
		var before := root.get_child_count()
		var data := {"type": "files", "files": ["res://models/menagerie/franka_emika_panda/scene.mjcf"]}
		var other := {"type": "files", "files": ["res://tests/editor_scene.tscn"]}
		dr["filter_idle"] = overlay.mouse_filter
		overlay.force_drag(other, null)
		await get_tree().process_frame
		dr["filter_scene_drag"] = overlay.mouse_filter # a scene drag stays with the viewport
		overlay.get_viewport().gui_cancel_drag()
		await get_tree().process_frame
		overlay.force_drag(data, null)
		await get_tree().process_frame
		dr["filter_model_drag"] = overlay.mouse_filter
		var at: Vector2 = overlay.get_global_rect().get_center()
		var vp := overlay.get_viewport()
		Input.warp_mouse(at) # windowed runs: the real cursor would otherwise leave the drop target
		var mm := InputEventMouseMotion.new()
		mm.position = at
		mm.global_position = at
		vp.push_input(mm)
		await get_tree().process_frame
		var up := InputEventMouseButton.new()
		up.button_index = MOUSE_BUTTON_LEFT
		up.pressed = false
		up.position = at
		up.global_position = at
		vp.push_input(up)
		await _wait(1.0)
		dr["filter_after"] = overlay.mouse_filter
		var created: Node = null
		for c in root.get_children():
			if c is MujocoModel3D and c != arm:
				created = c
		dr["created"] = created != null
		if created:
			dr["name"] = String(created.name)
			dr["owner_is_root"] = created.owner == root
			dr["selected"] = created in EditorInterface.get_selection().get_selected_nodes()
			dr["has_model"] = created.model != null
			dr["instances"] = world.get_stats().get("instances", 0)
			var ur2: UndoRedo = get_undo_redo().get_history_undo_redo(get_undo_redo().get_object_history_id(root))
			ur2.undo()
			await _wait(0.6)
			dr["after_undo"] = root.get_child_count() == before
		if dr["filter_after"] != Control.MOUSE_FILTER_IGNORE:
			overlay.get_viewport().gui_cancel_drag()
	r["viewport_drop"] = dr
	ok = ok and dr["overlays"] >= 1 and dr.get("filter_idle", -1) == Control.MOUSE_FILTER_IGNORE \
		and dr.get("filter_scene_drag", -1) == Control.MOUSE_FILTER_IGNORE and dr.get("filter_model_drag", -1) == Control.MOUSE_FILTER_STOP \
		and dr.get("created", false) and dr.get("owner_is_root", false) and dr.get("has_model", false) and dr.get("selected", false) \
		and dr.get("instances", 0) == 2 and dr.get("after_undo", false) and dr.get("filter_after", -1) == Control.MOUSE_FILTER_IGNORE

	# Joint gizmo (D76): dragging a joint's handle in the viewport poses it, undoably; clicking a body
	# highlights it and selects it in the inspector's body tree, and the tree highlights back.
	var gz := {}
	arm.position = Vector3(0, -0.45, 0) # the arm's middle at the editor camera's orbit center (zoom target)
	await _wait(0.3)
	EditorInterface.get_selection().clear()
	EditorInterface.get_selection().add_node(arm)
	EditorInterface.edit_node(arm)
	await _wait(0.5)
	var plugin_obj: Object = null
	for g in arm.get_gizmos():
		if g.get_plugin() and g.get_plugin().has_method("get_handle_points"):
			plugin_obj = g.get_plugin()
	gz["plugin"] = plugin_obj != null
	if plugin_obj:
		var pts: Dictionary = plugin_obj.get_handle_points(arm)
		gz["handles"] = pts.size()
		var vp3d := EditorInterface.get_editor_viewport_3d(0)
		var cam := vp3d.get_camera_3d()
		var surface: Control = null
		for d in drops:
			if d.get_parent() is Control and (d as Control).get_viewport() != null and d.is_visible_in_tree():
				surface = d.get_parent()
		var to_global := func(p3: Vector3) -> Vector2:
			return surface.get_global_transform() * cam.unproject_position(p3)
		var send := func(ev: InputEvent) -> void:
			surface.get_viewport().push_input(ev)
		var mouse := func(pos: Vector2, pressed: bool) -> InputEventMouseButton:
			var e := InputEventMouseButton.new()
			e.button_index = MOUSE_BUTTON_LEFT
			e.pressed = pressed
			e.position = pos
			e.global_position = pos
			if pressed:
				e.button_mask = MOUSE_BUTTON_MASK_LEFT
			return e
		var motion := func(pos: Vector2, rel: Vector2) -> InputEventMouseMotion:
			var e := InputEventMouseMotion.new()
			e.position = pos
			e.global_position = pos
			e.relative = rel
			e.button_mask = MOUSE_BUTTON_MASK_LEFT
			return e
		# Zoom in on the arm (the headless viewport is small): mouse wheel over the viewport.
		if surface:
			var center: Vector2 = surface.get_global_rect().get_center()
			for i in 60:
				if cam.unproject_position(arm.body("link0").global_transform.origin).distance_to(cam.unproject_position(arm.body("hand").global_transform.origin)) > 300:
					break
				var w := InputEventMouseButton.new()
				w.button_index = MOUSE_BUTTON_WHEEL_UP
				w.pressed = true
				w.factor = 1.0
				w.position = center
				w.global_position = center
				send.call(w)
				await get_tree().process_frame
			await _wait(0.5)
			pts = plugin_obj.get_handle_points(arm)
		# The hinge whose handle is farthest on screen from the others (joint1 and joint2 share an anchor).
		var jn := ""
		var best := -1.0
		for k in pts:
			if not String(k).begins_with("joint") or cam.is_position_behind(pts[k]):
				continue
			var dmin := 1e9
			for k2 in pts:
				if k2 != k:
					dmin = minf(dmin, cam.unproject_position(pts[k]).distance_to(cam.unproject_position(pts[k2])))
			if dmin > best:
				best = dmin
				jn = k
		gz["dragged"] = jn
		gz["handle_spacing_px"] = best
		var q_before: float = arm.joint(jn).position if jn != "" else 0.0
		var before_jp: Dictionary = arm.initial_joint_positions.duplicate()
		if surface and jn != "":
			var p0: Vector2 = to_global.call(pts[jn])
			send.call(motion.call(p0, Vector2.ZERO))
			send.call(mouse.call(p0, true))
			await get_tree().process_frame
			var p := p0
			for i in 6:
				p += Vector2(8, 4)
				send.call(motion.call(p, Vector2(8, 4)))
				await get_tree().process_frame
			send.call(mouse.call(p, false))
			await _wait(0.3)
			gz["q_before"] = q_before
			gz["q_after"] = arm.joint(jn).position
			gz["stored"] = arm.initial_joint_positions.get(jn, null)
			gz["highlight_after_drag"] = plugin_obj.get_highlight(arm)
			gz["handle_moved"] = (plugin_obj.get_handle_points(arm)[jn] as Vector3).distance_to(pts[jn])
			# The open inspector's pose slider follows the drag (in degrees), not a clamped value.
			await _wait(0.8)
			var slider_deg = null
			var pstack: Array[Node] = [EditorInterface.get_inspector()]
			while not pstack.is_empty():
				var pn: Node = pstack.pop_back()
				if pn is EditorProperty and pn.get_edited_property() == StringName("pose/" + jn):
					for c in pn.find_children("*", "Range", true, false):
						slider_deg = c.value
				for c in pn.get_children(true):
					pstack.append(c)
			gz["slider_deg"] = slider_deg
			gz["joint_deg"] = rad_to_deg(gz["q_after"])
			var ur3: UndoRedo = get_undo_redo().get_history_undo_redo(get_undo_redo().get_object_history_id(arm))
			ur3.undo()
			await _wait(0.3)
			gz["undo_restores"] = arm.initial_joint_positions == before_jp and absf(arm.joint(jn).position - q_before) < 1e-9
		# Click a body away from the handles.
		pts = plugin_obj.get_handle_points(arm)
		var clicked := ""
		gz["screen_size"] = surface.size if surface else Vector2()
		gz["arm_span_px"] = cam.unproject_position(arm.body("link0").global_transform.origin).distance_to(cam.unproject_position(arm.body("hand").global_transform.origin))
		for bn in ["link4", "link3", "link5", "link2", "link6"]:
			var bp: Vector3 = arm.body(bn).global_transform.origin
			if cam.is_position_behind(bp):
				continue
			var sp: Vector2 = cam.unproject_position(bp)
			var far := true
			for hp in pts.values():
				if cam.unproject_position(hp).distance_to(sp) < 20:
					far = false
			if far:
				var gp: Vector2 = to_global.call(bp)
				send.call(motion.call(gp, Vector2.ZERO))
				send.call(mouse.call(gp, true))
				await get_tree().process_frame
				send.call(mouse.call(gp, false))
				await _wait(0.3)
				clicked = bn
				# What MuJoCo's ray (MujocoWorld.cast_ray, the runtime API) hits along the same camera ray.
				var lp: Vector2 = cam.unproject_position(bp)
				var hit: Dictionary = world.cast_ray(cam.project_ray_origin(lp), cam.project_ray_origin(lp) + cam.project_ray_normal(lp) * 100.0, true, null, 0x3f)
				gz["cast_ray_body"] = hit["body"].get_name() if hit.get("body") else ""
				break
		gz["clicked_near"] = clicked
		gz["highlight_after_click"] = plugin_obj.get_highlight(arm)
		gz["arm_still_selected"] = arm in EditorInterface.get_selection().get_selected_nodes()
		gz["selected_after_click"] = EditorInterface.get_selection().get_selected_nodes().map(func(n): return String(n.name))
		# The inspector's body tree: the clicked body's row is selected; selecting a joint row highlights it.
		EditorInterface.inspect_object(arm)
		await _wait(0.3)
		var body_tree: Tree = null
		var tstack2: Array[Node] = [EditorInterface.get_inspector()]
		while not tstack2.is_empty():
			var n: Node = tstack2.pop_back()
			if n is Tree and n.get_root() and n.tooltip_text.contains("highlight"):
				body_tree = n
			for c in n.get_children(true):
				tstack2.append(c)
		gz["tree_found"] = body_tree != null
		if body_tree:
			gz["tree_selected"] = body_tree.get_selected().get_text(0) if body_tree.get_selected() else ""
			var it: TreeItem = body_tree.get_root()
			while it:
				if it.get_text(0).begins_with("joint4 "):
					break
				it = it.get_next_in_tree()
			if it:
				it.select(0)
				await get_tree().process_frame
				gz["highlight_after_tree"] = plugin_obj.get_highlight(arm)
				for a in OS.get_cmdline_user_args():
					if a.begins_with("--editor-shot="):
						await _wait(0.5)
						EditorInterface.get_editor_viewport_3d(0).get_texture().get_image().save_png(a.trim_prefix("--editor-shot="))
	arm.position = Vector3.ZERO
	await _wait(0.3)
	r["joint_gizmo"] = gz
	ok = ok and gz.get("plugin", false) and gz.get("handles", 0) >= 7 and absf(gz.get("q_after", 0.0) - gz.get("q_before", 0.0)) > 0.05 \
		and gz.get("stored", null) != null and absf(float(gz.get("stored", 0.0)) - gz.get("q_after", 0.0)) < 1e-9 \
		and gz.get("slider_deg") != null and absf(float(gz.get("slider_deg", 0.0)) - gz.get("joint_deg", 1e9)) < 0.05 \
		and gz.get("highlight_after_drag", Vector2i(-1, -1)).y >= 0 and gz.get("handle_moved", 0.0) > 1e-3 and gz.get("undo_restores", false) \
		and gz.get("highlight_after_click", Vector2i(-1, -1)).x >= 1 and gz.get("arm_still_selected", false) \
		and gz.get("tree_selected", "").begins_with("link") and gz.get("tree_selected", "") == gz.get("cast_ray_body", "?") and gz.get("highlight_after_tree", Vector2i(-1, -1)).y >= 0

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

# The tooltip of the configuration warning button on a node's row in the Scene dock, or "".
func _dock_warning(node_name: String) -> String:
	var stack: Array[Node] = [EditorInterface.get_base_control()]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is Tree and n.get_root() and n.get_root().get_text(0) == EditorInterface.get_edited_scene_root().name:
			var it: TreeItem = n.get_root()
			while it:
				if it.get_text(0) == node_name:
					for b in it.get_button_count(0):
						var tip := it.get_button_tooltip_text(0, b)
						if "warning" in tip.to_lower():
							return tip
					return ""
				it = it.get_next_in_tree()
		for c in n.get_children(true):
			stack.append(c)
	return "(row not found)"

func _shape_count(n: Node, cls: String) -> int:
	var c := 0
	for cs in n.find_children("*", "CollisionShape3D", true, false):
		if cs.shape and cs.shape.is_class(cls):
			c += 1
	return c

func _u_faces() -> PackedVector3Array:
	var st := SurfaceTool.new()
	var mesh := ArrayMesh.new()
	for b in [[Vector3(-0.5, 0, -0.1), Vector3(0.5, 0.2, 0.1)], [Vector3(-0.5, 0.2, -0.1), Vector3(-0.3, 1, 0.1)], [Vector3(0.3, 0.2, -0.1), Vector3(0.5, 1, 0.1)]]:
		var bm := BoxMesh.new()
		bm.size = b[1] - b[0]
		st.append_from(bm, 0, Transform3D(Basis(), (b[0] + b[1]) / 2))
	return st.commit().get_faces()

func _press_tool(text: String) -> bool:
	var stack: Array[Node] = [EditorInterface.get_base_control()]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is PopupMenu:
			for i in n.item_count:
				if n.get_item_text(i) == text:
					n.index_pressed.emit(i)
					return true
		for c in n.get_children(true):
			stack.append(c)
	return false

func _finish(passed: bool, data: Dictionary) -> void:
	data["test"] = "editor"
	data["passed"] = passed
	var f := FileAccess.open(out_path, FileAccess.WRITE)
	f.store_line(JSON.stringify(data))
	f.close()
	print("RESULT " + JSON.stringify(data))
	get_tree().quit(0 if passed else 1)
