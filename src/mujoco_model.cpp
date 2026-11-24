#include "mujoco_model.h"

#include "mj_util.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <vector>

namespace godot_mujoco {

MujocoModel::MujocoModel() {}

MujocoModel::~MujocoModel() {
	_free_runtime();
}

void MujocoModel::_free_runtime() {
	if (ref_model) {
		mj_deleteModel(ref_model);
		ref_model = nullptr;
	}
	if (named_spec) {
		mj_deleteSpec(named_spec);
		named_spec = nullptr;
	}
	if (spec) {
		mj_deleteSpec(spec);
		spec = nullptr;
	}
	if (vfs_ready) {
		mj_deleteVFS(&vfs);
		vfs_ready = false;
	}
}

void MujocoModel::_invalidate() {
	_free_runtime();
	parse_attempted = false;
	ref_attempted = false;
	parse_error = String();
	ref_error = String();
	visual_mesh_cache.clear();
	revision++;
	emit_changed();
}

Ref<MujocoModel> MujocoModel::from_string(const String &p_xml) {
	Ref<MujocoModel> m;
	m.instantiate();
	m->set_mjcf(p_xml);
	if (!m->ensure_parsed()) {
		UtilityFunctions::push_error("MujocoModel.from_string: ", m->get_parse_error());
	}
	return m;
}

void MujocoModel::set_mjcf(const String &p_mjcf) {
	mjcf = p_mjcf;
	_invalidate();
}

void MujocoModel::set_files(const Dictionary &p_files) {
	files = p_files;
	_invalidate();
}

void MujocoModel::set_godot_visuals(const Array &p_visuals) {
	godot_visuals = p_visuals;
	emit_changed();
}

bool MujocoModel::_ensure_vfs() {
	if (vfs_ready) {
		return true;
	}
	mj_defaultVFS(&vfs);
	vfs_ready = true;
	Array keys = files.keys();
	for (int i = 0; i < keys.size(); i++) {
		String key = keys[i];
		PackedByteArray data = files[key];
		int r = mj_addBufferVFS(&vfs, key.utf8().get_data(), data.ptr(), (int)data.size());
		if (r != 0) {
			UtilityFunctions::push_warning("MujocoModel: could not add file '", key, "' to the model's file set (", r, ").");
		}
	}
	return true;
}

bool MujocoModel::ensure_parsed() {
	if (spec) {
		return true;
	}
	if (parse_attempted) {
		return false;
	}
	parse_attempted = true;
	if (mjcf.is_empty()) {
		parse_error = "The model has no MJCF text.";
		return false;
	}
	_ensure_vfs();
	char err[1024] = "";
	spec = mj_parseXMLString(mjcf.utf8().get_data(), &vfs, err, sizeof(err));
	if (!spec) {
		parse_error = String::utf8(err);
		return false;
	}
	return true;
}

mjSpec *MujocoModel::get_spec() {
	return ensure_parsed() ? spec : nullptr;
}

const mjVFS *MujocoModel::get_vfs() {
	_ensure_vfs();
	return &vfs;
}

String MujocoModel::get_vfs_prefix() const {
	return vformat("__m%x_r%d/", (int64_t)(uint64_t)get_instance_id() & 0x7fffffffffffffff, (int64_t)revision);
}

static const mjtObj NAMED_TYPES[] = { mjOBJ_BODY, mjOBJ_JOINT, mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA,
	mjOBJ_LIGHT, mjOBJ_ACTUATOR, mjOBJ_SENSOR, mjOBJ_TENDON };

mjSpec *MujocoModel::get_named_spec() {
	if (named_spec) {
		return named_spec;
	}
	if (!ensure_parsed()) {
		return nullptr;
	}
	named_spec = mj_copySpec(spec);
	if (!named_spec) {
		return nullptr;
	}
	for (mjtObj type : NAMED_TYPES) {
		int index = 0;
		for (mjsElement *e = mjs_firstElement(named_spec, type); e; e = mjs_nextElement(named_spec, e), index++) {
			if (type == mjOBJ_BODY && index == 0) {
				continue; // world body
			}
			const char *n = mjs_getString(mjs_getName(e));
			if (n && n[0]) {
				continue;
			}
			int k = index;
			std::string candidate;
			do {
				candidate = std::string("__") + mju_type2Str(type) + std::to_string(k);
				k += 100000;
			} while (mjs_findElement(named_spec, type, candidate.c_str()));
			mjs_setName(e, candidate.c_str());
		}
	}
	return named_spec;
}

const mjModel *MujocoModel::get_reference_model() {
	if (ref_model) {
		return ref_model;
	}
	if (ref_attempted) {
		return nullptr;
	}
	ref_attempted = true;
	mjSpec *s = get_named_spec();
	if (!s) {
		ref_error = parse_error.is_empty() ? String("Could not copy the model spec.") : parse_error;
		return nullptr;
	}
	ref_model = mj_compile(s, get_vfs());
	if (!ref_model) {
		ref_error = String::utf8(mjs_getError(s));
	}
	return ref_model;
}

String MujocoModel::to_mjcf() {
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V_MSG(s, String(), "MujocoModel.to_mjcf: " + parse_error);
	// mj_saveXMLString only writes compiled specs.
	mjModel *m = mj_compile(s, get_vfs());
	ERR_FAIL_NULL_V_MSG(m, String(), "MujocoModel.to_mjcf: " + String::utf8(mjs_getError(s)));
	mj_deleteModel(m);
	char err[1024] = "";
	int n = mj_saveXMLString(s, nullptr, 0, err, sizeof(err));
	ERR_FAIL_COND_V_MSG(n <= 0, String(), "MujocoModel.to_mjcf: " + String::utf8(err));
	std::vector<char> buf(n + 1);
	if (mj_saveXMLString(s, buf.data(), n + 1, err, sizeof(err)) != 0) {
		ERR_FAIL_V_MSG(String(), "MujocoModel.to_mjcf: " + String::utf8(err));
	}
	return String::utf8(buf.data());
}

String MujocoModel::validate() {
	if (!ensure_parsed()) {
		return parse_error;
	}
	const mjModel *m = get_reference_model();
	return m ? String() : ref_error;
}

PackedStringArray MujocoModel::_names_of(mjtObj type) {
	PackedStringArray out;
	mjSpec *s = get_spec();
	if (!s) {
		return out;
	}
	for (mjsElement *e = mjs_firstElement(s, type); e; e = mjs_nextElement(s, e)) {
		String n = spec_name(e);
		if (!n.is_empty() && !(type == mjOBJ_BODY && n == "world")) {
			out.push_back(n);
		}
	}
	return out;
}

PackedStringArray MujocoModel::get_body_names() { return _names_of(mjOBJ_BODY); }
PackedStringArray MujocoModel::get_joint_names() { return _names_of(mjOBJ_JOINT); }
PackedStringArray MujocoModel::get_actuator_names() { return _names_of(mjOBJ_ACTUATOR); }
PackedStringArray MujocoModel::get_site_names() { return _names_of(mjOBJ_SITE); }
PackedStringArray MujocoModel::get_sensor_names() { return _names_of(mjOBJ_SENSOR); }
PackedStringArray MujocoModel::get_keyframe_names() { return _names_of(mjOBJ_KEY); }

void MujocoModel::_bind_methods() {
	ClassDB::bind_static_method("MujocoModel", D_METHOD("from_string", "xml"), &MujocoModel::from_string);
	ClassDB::bind_method(D_METHOD("set_mjcf", "mjcf"), &MujocoModel::set_mjcf);
	ClassDB::bind_method(D_METHOD("get_mjcf"), &MujocoModel::get_mjcf);
	ClassDB::bind_method(D_METHOD("set_files", "files"), &MujocoModel::set_files);
	ClassDB::bind_method(D_METHOD("get_files"), &MujocoModel::get_files);
	ClassDB::bind_method(D_METHOD("set_godot_visuals", "visuals"), &MujocoModel::set_godot_visuals);
	ClassDB::bind_method(D_METHOD("get_godot_visuals"), &MujocoModel::get_godot_visuals);
	ClassDB::bind_method(D_METHOD("set_import_log", "log"), &MujocoModel::set_import_log);
	ClassDB::bind_method(D_METHOD("get_import_log"), &MujocoModel::get_import_log);
	ClassDB::bind_method(D_METHOD("set_default_up_axis", "axis"), &MujocoModel::set_default_up_axis);
	ClassDB::bind_method(D_METHOD("get_default_up_axis"), &MujocoModel::get_default_up_axis);

	ClassDB::bind_method(D_METHOD("to_mjcf"), &MujocoModel::to_mjcf);
	ClassDB::bind_method(D_METHOD("validate"), &MujocoModel::validate);
	ClassDB::bind_method(D_METHOD("get_body_names"), &MujocoModel::get_body_names);
	ClassDB::bind_method(D_METHOD("get_joint_names"), &MujocoModel::get_joint_names);
	ClassDB::bind_method(D_METHOD("get_actuator_names"), &MujocoModel::get_actuator_names);
	ClassDB::bind_method(D_METHOD("get_site_names"), &MujocoModel::get_site_names);
	ClassDB::bind_method(D_METHOD("get_sensor_names"), &MujocoModel::get_sensor_names);
	ClassDB::bind_method(D_METHOD("get_keyframe_names"), &MujocoModel::get_keyframe_names);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "mjcf", PROPERTY_HINT_MULTILINE_TEXT, "", PROPERTY_USAGE_STORAGE), "set_mjcf", "get_mjcf");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "files", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_files", "get_files");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "godot_visuals", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_godot_visuals", "get_godot_visuals");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "import_log", PROPERTY_HINT_MULTILINE_TEXT, "", PROPERTY_USAGE_DEFAULT | PROPERTY_USAGE_READ_ONLY), "set_import_log", "get_import_log");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "default_up_axis", PROPERTY_HINT_ENUM, "Z,Y"), "set_default_up_axis", "get_default_up_axis");

	BIND_ENUM_CONSTANT(UP_AXIS_Z);
	BIND_ENUM_CONSTANT(UP_AXIS_Y);
}

} // namespace godot_mujoco
