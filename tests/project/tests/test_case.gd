# Base class for tests: call finish(passed, data) once. Writes a JSON line to --out (if given)
# and prints "RESULT <json>".
class_name TestCase
extends Node3D

var _done := false

func arg(key: String, default = "") -> String:
	return get_meta("args", {}).get(key, default)

func finish(passed: bool, data: Dictionary) -> void:
	if _done:
		return
	_done = true
	data["test"] = name
	data["passed"] = passed
	var line := JSON.stringify(data)
	print("RESULT " + line)
	var out := arg("out")
	if out != "":
		var f := FileAccess.open(out, FileAccess.WRITE)
		f.store_line(line)
		f.close()
	get_tree().quit(0 if passed else 1)
