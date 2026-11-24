#include "mujoco_model.h"

#include "mj_util.h"
#include "mujoco_spec.h"

#include <godot_cpp/variant/packed_vector3_array.hpp>

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <vector>

namespace godot_mujoco {

MujocoModel::MujocoModel() {}

MujocoModel::~MujocoModel() {
	_free_runtime();
}

void MujocoModel::_free_runtime() {
	std::lock_guard<std::mutex> lock(spec_mutex);
	if (attach_spec) {
		mj_deleteSpec(attach_spec);
		attach_spec = nullptr;
	}
	ref_model.reset();
	if (named_spec) {
		mj_deleteSpec(named_spec);
		named_spec = nullptr;
	}
	if (spec) {
		mj_deleteSpec(spec);
		spec = nullptr;
		spec_serial++;
	}
	for (mjSpec *a : attached_specs) {
		mj_deleteSpec(a);
	}
	attached_specs.clear();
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
	spec_modified = false;
	_invalidate();
}

String MujocoModel::get_mjcf() const {
	if (spec_modified && spec) {
		// A model edited in code saves its spec (SPEC §5.6).
		String text = const_cast<MujocoModel *>(this)->to_mjcf();
		if (!text.is_empty()) {
			return text;
		}
	}
	return mjcf;
}

void MujocoModel::set_files(const Dictionary &p_files) {
	files = p_files;
	files_revision++;
	_invalidate();
}

void MujocoModel::_spec_edited() {
	std::lock_guard<std::mutex> lock(spec_mutex);
	spec_modified = true;
	if (attach_spec) {
		mj_deleteSpec(attach_spec);
		attach_spec = nullptr;
	}
	ref_model.reset();
	if (named_spec) {
		mj_deleteSpec(named_spec);
		named_spec = nullptr;
	}
	ref_attempted = false;
	ref_error = String();
	visual_mesh_cache.clear();
	revision++;
	emit_changed();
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
	_ensure_vfs();
	if (mjcf.is_empty()) {
		spec = mj_makeSpec(); // MujocoModel.new(): an empty model built in code
		return true;
	}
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
	return vformat("__m%x_r%d/", (int64_t)(uint64_t)get_instance_id() & 0x7fffffffffffffff, (int64_t)files_revision);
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
		return ref_model.get();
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
	ref_model = std::shared_ptr<mjModel>(mj_compile(s, get_vfs()), [](mjModel *p_m) {
		if (p_m) {
			mj_deleteModel(p_m);
		}
	});
	if (!ref_model) {
		ref_error = String::utf8(mjs_getError(s));
	}
	return ref_model.get();
}

std::shared_ptr<mjModel> MujocoModel::get_reference_model_shared() {
	get_reference_model();
	return ref_model;
}

mjSpec *MujocoModel::get_attach_spec() {
	if (attach_spec) {
		return attach_spec;
	}
	if (!get_reference_model()) { // compiles the named spec (with keyframes) first
		return nullptr;
	}
	std::lock_guard<std::mutex> lock(spec_mutex);
	attach_spec = mj_copySpec(named_spec);
	if (attach_spec) {
		// Keyframes belong to instances and are applied after compiling (SPEC §6.2).
		std::vector<mjsElement *> keys;
		for (mjsElement *e = mjs_firstElement(attach_spec, mjOBJ_KEY); e; e = mjs_nextElement(attach_spec, e)) {
			keys.push_back(e);
		}
		for (mjsElement *e : keys) {
			mjs_delete(attach_spec, e);
		}
	}
	return attach_spec;
}

mjSpec *MujocoModel::copy_attach_spec() {
	std::lock_guard<std::mutex> lock(spec_mutex);
	return attach_spec ? mj_copySpec(attach_spec) : nullptr;
}

mjSpec *MujocoModel::copy_named_spec() {
	std::lock_guard<std::mutex> lock(spec_mutex);
	return named_spec ? mj_copySpec(named_spec) : nullptr;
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

// "Save as MJCF" (SPEC §5.1, §9.1): the spec as a new source file, plus the files it uses next to it.
Error MujocoModel::save_mjcf(const String &p_path) {
	String text = to_mjcf();
	ERR_FAIL_COND_V_MSG(text.is_empty(), ERR_CANT_CREATE, "MujocoModel.save_mjcf: the model doesn't compile.");
	String abs = ProjectSettings::get_singleton()->globalize_path(p_path);
	DirAccess::make_dir_recursive_absolute(abs.get_base_dir());
	Ref<FileAccess> f = FileAccess::open(abs, FileAccess::WRITE);
	ERR_FAIL_COND_V_MSG(f.is_null(), ERR_FILE_CANT_WRITE, "MujocoModel.save_mjcf: cannot write " + abs);
	f->store_string(text);
	f->close();
	Array keys = files.keys();
	for (int i = 0; i < keys.size(); i++) {
		String path = abs.get_base_dir().path_join(String(keys[i]));
		DirAccess::make_dir_recursive_absolute(path.get_base_dir());
		Ref<FileAccess> ff = FileAccess::open(path, FileAccess::WRITE);
		ERR_FAIL_COND_V_MSG(ff.is_null(), ERR_FILE_CANT_WRITE, "MujocoModel.save_mjcf: cannot write " + path);
		ff->store_buffer(files[keys[i]]);
	}
	return OK;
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

// ---------------------------------------------------------------------------------------------
// Spec editing (SPEC §5.6)

static mjtObj kind_to_type(const String &p_kind) {
	int t = mju_str2Type(p_kind.utf8().get_data());
	return (mjtObj)t;
}

Ref<MujocoSpecBody> MujocoModel::get_world_body() {
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V_MSG(s, Ref<MujocoSpecBody>(), "MujocoModel: " + parse_error);
	return MujocoSpecElement::wrap(this, mjs_findBody(s, "world")->element);
}

Ref<MujocoSpecElement> MujocoModel::find(const String &p_kind, const String &p_name) {
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V_MSG(s, Ref<MujocoSpecElement>(), "MujocoModel: " + parse_error);
	mjtObj type = kind_to_type(p_kind);
	ERR_FAIL_COND_V_MSG(type == mjOBJ_UNKNOWN, Ref<MujocoSpecElement>(), "MujocoModel.find: unknown kind " + p_kind);
	return MujocoSpecElement::wrap(this, mjs_findElement(s, type, p_name.utf8().get_data()));
}

Ref<MujocoSpecBody> MujocoModel::find_body(const String &p_name) {
	return find("body", p_name);
}

TypedArray<MujocoSpecElement> MujocoModel::get_elements(const String &p_kind) {
	TypedArray<MujocoSpecElement> out;
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V(s, out);
	mjtObj type = kind_to_type(p_kind);
	ERR_FAIL_COND_V_MSG(type == mjOBJ_UNKNOWN, out, "MujocoModel.get_elements: unknown kind " + p_kind);
	for (mjsElement *e = mjs_firstElement(s, type); e; e = mjs_nextElement(s, e)) {
		out.push_back(MujocoSpecElement::wrap(this, e));
	}
	return out;
}

#define GM_ADD_TOP(m_method, m_expr)                                              \
	Ref<MujocoSpecElement> MujocoModel::m_method(const String &p_name) {          \
		mjSpec *s = get_spec();                                                   \
		ERR_FAIL_NULL_V_MSG(s, Ref<MujocoSpecElement>(), "MujocoModel: " + parse_error); \
		mjsElement *e = (m_expr)->element;                                        \
		if (!p_name.is_empty()) {                                                 \
			mjs_setName(e, p_name.utf8().get_data());                             \
		}                                                                         \
		_spec_edited();                                                           \
		return MujocoSpecElement::wrap(this, e);                                  \
	}

GM_ADD_TOP(add_actuator, mjs_addActuator(s, nullptr))
GM_ADD_TOP(add_sensor, mjs_addSensor(s))
GM_ADD_TOP(add_tendon, mjs_addTendon(s, nullptr))
GM_ADD_TOP(add_equality, mjs_addEquality(s, nullptr))
GM_ADD_TOP(add_keyframe, mjs_addKey(s))
GM_ADD_TOP(add_material, mjs_addMaterial(s, nullptr))
GM_ADD_TOP(add_exclude, mjs_addExclude(s))

Ref<MujocoSpecElement> MujocoModel::add_mesh(const String &p_name, const PackedVector3Array &p_vertices, const PackedInt32Array &p_faces) {
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V_MSG(s, Ref<MujocoSpecElement>(), "MujocoModel: " + parse_error);
	mjsMesh *m = mjs_addMesh(s, nullptr);
	if (!p_name.is_empty()) {
		mjs_setName(m->element, p_name.utf8().get_data());
	}
	std::vector<float> v;
	v.reserve(p_vertices.size() * 3);
	for (const Vector3 &p : p_vertices) {
		v.push_back(p.x);
		v.push_back(p.y);
		v.push_back(p.z);
	}
	mjs_setFloat(m->uservert, v.data(), (int)v.size());
	if (!p_faces.is_empty()) {
		mjs_setInt(m->userface, p_faces.ptr(), (int)p_faces.size());
	}
	_spec_edited();
	return MujocoSpecElement::wrap(this, m->element);
}

static void prefix_files_of(mjSpec *s, const std::string &prefix) {
	auto pre = [&](mjString *str) {
		const char *v = mjs_getString(str);
		if (v && v[0]) {
			mjs_setString(str, (prefix + v).c_str());
		}
	};
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_MESH); e; e = mjs_nextElement(s, e)) {
		pre(mjs_asMesh(e)->file);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_HFIELD); e; e = mjs_nextElement(s, e)) {
		pre(mjs_asHField(e)->file);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_SKIN); e; e = mjs_nextElement(s, e)) {
		pre(mjs_asSkin(e)->file);
	}
	for (mjsElement *e = mjs_firstElement(s, mjOBJ_TEXTURE); e; e = mjs_nextElement(s, e)) {
		mjsTexture *t = mjs_asTexture(e);
		pre(t->file);
		for (int i = 0; const char *cf = mjs_getInStringVec(t->cubefiles, i); i++) {
			if (cf[0]) {
				mjs_setInStringVec(t->cubefiles, i, (prefix + cf).c_str());
			}
		}
	}
}

Ref<MujocoSpecElement> MujocoModel::attach(const Ref<MujocoModel> &p_child, const Ref<MujocoSpecElement> &p_at, const String &p_prefix) {
	mjSpec *s = get_spec();
	ERR_FAIL_NULL_V_MSG(s, Ref<MujocoSpecElement>(), "MujocoModel.attach: " + parse_error);
	ERR_FAIL_COND_V_MSG(p_child.is_null() || !p_child->get_spec(), Ref<MujocoSpecElement>(), "MujocoModel.attach: invalid child model.");
	ERR_FAIL_COND_V_MSG(p_at.is_null() || !p_at->get_element() || p_at->get_model().ptr() != this, Ref<MujocoSpecElement>(),
			"MujocoModel.attach: 'at' must be a body, site or frame of this model.");
	mjsElement *at = p_at->get_element();
	mjSpec *copy = mj_copySpec(p_child->get_spec());
	// The child's files join this model's file set under the prefix.
	std::string fprefix = std::string("attached/") + p_prefix.utf8().get_data();
	prefix_files_of(copy, fprefix);
	mjs_setString(copy->compiler.meshdir, "");
	mjs_setString(copy->compiler.texturedir, "");
	Dictionary cf = p_child->get_files();
	Array keys = cf.keys();
	_ensure_vfs();
	for (int i = 0; i < keys.size(); i++) {
		String key = String::utf8(fprefix.c_str()) + String(keys[i]);
		PackedByteArray data = cf[keys[i]];
		files[key] = data;
		mj_addBufferVFS(&vfs, key.utf8().get_data(), data.ptr(), (int)data.size());
	}
	files_revision++;
	// Keyframes aren't merged (SPEC §6.2), and the world body's contents go through a frame.
	std::vector<mjsElement *> rm;
	for (mjsElement *e = mjs_firstElement(copy, mjOBJ_KEY); e; e = mjs_nextElement(copy, e)) {
		rm.push_back(e);
	}
	for (mjsElement *e : rm) {
		mjs_delete(copy, e);
	}
	mjsBody *cwb = mjs_findBody(copy, "world");
	std::vector<mjsElement *> top;
	for (mjtObj type : { mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_FRAME }) {
		for (mjsElement *e = mjs_firstChild(cwb, type, 0); e; e = mjs_nextChild(cwb, e, 0)) {
			if (!mjs_getFrame(e)) {
				top.push_back(e);
			}
		}
	}
	mjsFrame *wrap = mjs_addFrame(cwb, nullptr);
	for (mjsElement *e : top) {
		mjs_setFrame(e, wrap);
	}
	mjsElement *parent = at;
	mjsFrame *site_frame = nullptr;
	if (at->elemtype == mjOBJ_SITE) {
		// Attach to the site's body, in a frame at the site's pose.
		mjsSite *site = mjs_asSite(at);
		mjsBody *b = mjs_getParent(at);
		site_frame = mjs_addFrame(b, mjs_getFrame(at));
		for (int i = 0; i < 3; i++) {
			site_frame->pos[i] = site->pos[i];
		}
		for (int i = 0; i < 4; i++) {
			site_frame->quat[i] = site->quat[i];
		}
		site_frame->alt = site->alt;
		parent = site_frame->element;
	}
	mjsElement *att = mjs_attach(parent, wrap->element, p_prefix.utf8().get_data(), "");
	if (!att) {
		String err = String::utf8(mjs_getError(s));
		mj_deleteSpec(copy);
		ERR_FAIL_V_MSG(Ref<MujocoSpecElement>(), "MujocoModel.attach: " + err);
	}
	attached_specs.push_back(copy);
	_spec_edited();
	return MujocoSpecElement::wrap(this, att);
}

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
	ClassDB::bind_method(D_METHOD("save_mjcf", "path"), &MujocoModel::save_mjcf);
	ClassDB::bind_method(D_METHOD("validate"), &MujocoModel::validate);
	ClassDB::bind_method(D_METHOD("get_body_names"), &MujocoModel::get_body_names);
	ClassDB::bind_method(D_METHOD("get_joint_names"), &MujocoModel::get_joint_names);
	ClassDB::bind_method(D_METHOD("get_actuator_names"), &MujocoModel::get_actuator_names);
	ClassDB::bind_method(D_METHOD("get_site_names"), &MujocoModel::get_site_names);
	ClassDB::bind_method(D_METHOD("get_sensor_names"), &MujocoModel::get_sensor_names);
	ClassDB::bind_method(D_METHOD("get_keyframe_names"), &MujocoModel::get_keyframe_names);

	ClassDB::bind_method(D_METHOD("get_world_body"), &MujocoModel::get_world_body);
	ClassDB::bind_method(D_METHOD("find", "kind", "name"), &MujocoModel::find);
	ClassDB::bind_method(D_METHOD("find_body", "name"), &MujocoModel::find_body);
	ClassDB::bind_method(D_METHOD("find_joint", "name"), &MujocoModel::find_joint);
	ClassDB::bind_method(D_METHOD("find_geom", "name"), &MujocoModel::find_geom);
	ClassDB::bind_method(D_METHOD("find_site", "name"), &MujocoModel::find_site);
	ClassDB::bind_method(D_METHOD("find_actuator", "name"), &MujocoModel::find_actuator);
	ClassDB::bind_method(D_METHOD("find_sensor", "name"), &MujocoModel::find_sensor);
	ClassDB::bind_method(D_METHOD("find_tendon", "name"), &MujocoModel::find_tendon);
	ClassDB::bind_method(D_METHOD("find_equality", "name"), &MujocoModel::find_equality);
	ClassDB::bind_method(D_METHOD("find_keyframe", "name"), &MujocoModel::find_keyframe);
	ClassDB::bind_method(D_METHOD("find_mesh", "name"), &MujocoModel::find_mesh);
	ClassDB::bind_method(D_METHOD("find_material", "name"), &MujocoModel::find_material);
	ClassDB::bind_method(D_METHOD("get_elements", "kind"), &MujocoModel::get_elements);
	ClassDB::bind_method(D_METHOD("add_actuator", "name"), &MujocoModel::add_actuator, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_sensor", "name"), &MujocoModel::add_sensor, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_tendon", "name"), &MujocoModel::add_tendon, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_equality", "name"), &MujocoModel::add_equality, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_keyframe", "name"), &MujocoModel::add_keyframe, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_material", "name"), &MujocoModel::add_material, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_exclude", "name"), &MujocoModel::add_exclude, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_mesh", "name", "vertices", "faces"), &MujocoModel::add_mesh);
	ClassDB::bind_method(D_METHOD("attach", "child", "at", "prefix"), &MujocoModel::attach);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "mjcf", PROPERTY_HINT_MULTILINE_TEXT, "", PROPERTY_USAGE_STORAGE), "set_mjcf", "get_mjcf");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "files", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_files", "get_files");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "godot_visuals", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_godot_visuals", "get_godot_visuals");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "import_log", PROPERTY_HINT_MULTILINE_TEXT, "", PROPERTY_USAGE_DEFAULT | PROPERTY_USAGE_READ_ONLY), "set_import_log", "get_import_log");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "default_up_axis", PROPERTY_HINT_ENUM, "Z,Y"), "set_default_up_axis", "get_default_up_axis");

	BIND_ENUM_CONSTANT(UP_AXIS_Z);
	BIND_ENUM_CONSTANT(UP_AXIS_Y);
}

} // namespace godot_mujoco
