#include "mujoco_importer.h"

#include "mj_util.h"
#include "mujoco_decomposition.h"
#include "mujoco_inspector.h"

#include <godot_cpp/classes/editor_selection.hpp>

#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <string>
#include <vector>

namespace godot_mujoco {

// ---------------------------------------------------------------------------------------------
// Helpers

static bool is_mujoco_mesh_format(const String &p_ext) {
	String e = p_ext.to_lower();
	return e == "stl" || e == "obj" || e == "msh";
}

struct ImportContext {
	SourceKind kind;
	String source; // res:// path
	String source_abs;
	String base_dir; // absolute directory of the source file
	PackedStringArray package_roots; // absolute
	bool visual_meshes = true;
	int concave_collision = 0;
	Dictionary files; // VFS key -> PackedByteArray
	HashMap<String, String> key_for_path; // absolute source path -> VFS key
	PackedStringArray log;
	String error;

	void info(const String &p_msg) { log.push_back(p_msg); }
	void warn(const String &p_msg) {
		log.push_back("WARNING: " + p_msg);
		UtilityFunctions::push_warning(vformat("MuJoCo import of %s: %s", source, p_msg));
	}
};

// Resolves a file reference the way MuJoCo does (relative to the model file and the asset
// directory), plus package:// URLs against the package roots (SPEC §5.1).
static String resolve_path(ImportContext &ctx, const String &p_file, const String &p_dir, bool p_strip) {
	String f = p_file;
	if (f.begins_with("package://")) {
		String rest = f.substr(10);
		String pkg = rest.get_slice("/", 0);
		String inner = rest.substr(pkg.length() + 1);
		for (const String &root : ctx.package_roots) {
			String a = root.path_join(rest);
			if (FileAccess::file_exists(a)) {
				return a;
			}
			if (root.get_file() == pkg) {
				String b = root.path_join(inner);
				if (FileAccess::file_exists(b)) {
					return b;
				}
			}
		}
		ctx.error = vformat("Cannot resolve '%s': no package root contains '%s' (import option package_roots, Project Setting physics/mujoco/package_roots).", p_file, pkg);
		return String();
	}
	if (f.begins_with("file://")) {
		f = f.substr(7);
	}
	if (p_strip) {
		f = f.get_file();
	}
	if (f.is_absolute_path()) {
		return f.simplify_path();
	}
	String dir = p_dir.is_empty() ? ctx.base_dir : (p_dir.is_absolute_path() ? p_dir : ctx.base_dir.path_join(p_dir));
	return dir.path_join(f).simplify_path();
}

static String unique_key(ImportContext &ctx, const String &p_folder, const String &p_name) {
	String base = p_name.get_basename().validate_filename();
	String ext = p_name.get_extension();
	String key = p_folder + String("/") + base + (ext.is_empty() ? "" : "." + ext);
	int k = 2;
	while (ctx.files.has(key)) {
		key = vformat("%s/%s_%d%s", p_folder, base, k++, ext.is_empty() ? "" : "." + ext);
	}
	return key;
}

// Reads a file into the file set; returns its VFS key, or "" on error.
static String add_file(ImportContext &ctx, const String &p_abs, const String &p_folder) {
	if (ctx.key_for_path.has(p_abs)) {
		return ctx.key_for_path[p_abs];
	}
	if (!FileAccess::file_exists(p_abs)) {
		ctx.error = "File not found: " + p_abs;
		return String();
	}
	PackedByteArray data = FileAccess::get_file_as_bytes(p_abs);
	String key = unique_key(ctx, p_folder, p_abs.get_file());
	ctx.files[key] = data;
	ctx.key_for_path[p_abs] = key;
	ctx.info(vformat("file %s <- %s (%d bytes)", key, p_abs, data.size()));
	return key;
}

static String to_res_path(const String &p_abs) {
	String local = ProjectSettings::get_singleton()->localize_path(p_abs);
	return local.begins_with("res://") ? local : String();
}

// Triangles of a Godot scene, in the scene root's frame, including the root's own transform.
static void collect_triangles(Node *p_node, const Transform3D &p_xform, PackedVector3Array &r_verts, PackedInt32Array &r_faces) {
	Transform3D x = p_xform;
	if (Node3D *n3 = Object::cast_to<Node3D>(p_node)) {
		x = p_xform * n3->get_transform();
	}
	if (MeshInstance3D *mi = Object::cast_to<MeshInstance3D>(p_node)) {
		Ref<Mesh> mesh = mi->get_mesh();
		if (mesh.is_valid()) {
			for (int s = 0; s < mesh->get_surface_count(); s++) {
				Array arrays = mesh->surface_get_arrays(s);
				PackedVector3Array v = arrays[Mesh::ARRAY_VERTEX];
				PackedInt32Array idx;
				if (arrays[Mesh::ARRAY_INDEX].get_type() == Variant::PACKED_INT32_ARRAY) {
					idx = arrays[Mesh::ARRAY_INDEX];
				}
				int base = r_verts.size();
				for (int i = 0; i < v.size(); i++) {
					r_verts.push_back(x.xform(v[i]));
				}
				if (idx.is_empty()) {
					for (int i = 0; i + 2 < v.size(); i += 3) {
						r_faces.push_back(base + i);
						r_faces.push_back(base + i + 1);
						r_faces.push_back(base + i + 2);
					}
				} else {
					for (int i = 0; i + 2 < idx.size(); i += 3) {
						r_faces.push_back(base + idx[i]);
						r_faces.push_back(base + idx[i + 1]);
						r_faces.push_back(base + idx[i + 2]);
					}
				}
			}
		}
	}
	for (int i = 0; i < p_node->get_child_count(); i++) {
		collect_triangles(p_node->get_child(i), x, r_verts, r_faces);
	}
}

static String obj_from_triangles(const PackedVector3Array &p_verts, const PackedInt32Array &p_faces) {
	PackedStringArray lines;
	lines.push_back("# converted by godot_mujoco from a Godot scene");
	for (int i = 0; i < p_verts.size(); i++) {
		lines.push_back(vformat("v %.9f %.9f %.9f", p_verts[i].x, p_verts[i].y, p_verts[i].z));
	}
	// Godot's front faces are clockwise; OBJ (and MuJoCo) faces are counter-clockwise.
	for (int i = 0; i + 2 < p_faces.size(); i += 3) {
		lines.push_back(vformat("f %d %d %d", p_faces[i] + 1, p_faces[i + 2] + 1, p_faces[i + 1] + 1));
	}
	return String("\n").join(lines) + "\n";
}

// Pose of an element (geom or body) in its parent body's frame, including enclosing frames.
template <typename T>
static Transform3D element_local_pose(mjSpec *s, T *el) {
	double q[4];
	const char *err = mjs_resolveOrientation(q, s->compiler.degree, s->compiler.eulerseq, &el->alt);
	if (err || el->alt.type == mjORIENTATION_QUAT) {
		for (int i = 0; i < 4; i++) {
			q[i] = el->quat[i];
		}
	}
	Transform3D t = xform_from_quat(el->pos, q);
	for (mjsFrame *f = mjs_getFrame(el->element); f; f = mjs_getFrame(f->element)) {
		double fq[4];
		const char *ferr = mjs_resolveOrientation(fq, s->compiler.degree, s->compiler.eulerseq, &f->alt);
		if (ferr || f->alt.type == mjORIENTATION_QUAT) {
			for (int i = 0; i < 4; i++) {
				fq[i] = f->quat[i];
			}
		}
		t = xform_from_quat(f->pos, fq) * t;
	}
	return t;
}

// Lists <include file="..."> elements recursively, for the import log.
static void list_includes(const String &p_abs, PackedStringArray &r_out, int p_depth) {
	if (p_depth > 16) {
		return;
	}
	String text = FileAccess::get_file_as_string(p_abs);
	int i = 0;
	while ((i = text.find("<include", i)) >= 0) {
		int end = text.find(">", i);
		int f = text.find("file=", i);
		if (end < 0 || f < 0 || f > end) {
			i++;
			continue;
		}
		String q = text.substr(f + 5, 1);
		int close = text.find(q, f + 6);
		String file = text.substr(f + 6, close - f - 6);
		String abs = p_abs.get_base_dir().path_join(file).simplify_path();
		r_out.push_back(abs);
		list_includes(abs, r_out, p_depth + 1);
		i = end;
	}
}

// URDF: keep <visual> elements (MuJoCo's URDF reader discards them by default, SPEC §5.1.1).
static String urdf_keep_visuals(const String &p_text) {
	if (p_text.contains("discardvisual")) {
		return p_text;
	}
	int c = p_text.find("<compiler");
	if (c >= 0 && p_text.find("<mujoco") >= 0) {
		return p_text.insert(c + 9, " discardvisual=\"false\"");
	}
	int r = p_text.find("<robot");
	if (r < 0) {
		return p_text;
	}
	int end = p_text.find(">", r);
	if (end < 0) {
		return p_text;
	}
	if (p_text.find("<mujoco") >= 0) {
		int mj = p_text.find("<mujoco");
		int mjend = p_text.find(">", mj);
		return p_text.insert(mjend + 1, "<compiler discardvisual=\"false\"/>");
	}
	return p_text.insert(end + 1, "\n  <mujoco><compiler discardvisual=\"false\"/></mujoco>");
}

static bool xml_root_is(const String &p_text, const String &p_tag) {
	int i = 0;
	while (true) {
		i = p_text.find("<", i);
		if (i < 0) {
			return false;
		}
		if (p_text.substr(i, 2) == "<?" || p_text.substr(i, 2) == "<!") {
			i++;
			continue;
		}
		String rest = p_text.substr(i + 1, p_tag.length() + 1);
		return rest.begins_with(p_tag) && (rest.length() == p_tag.length() || !rest.substr(p_tag.length(), 1).is_valid_identifier());
	}
}

// ---------------------------------------------------------------------------------------------
// Import

Error import_model_file(const String &p_source, SourceKind p_kind, const Dictionary &p_options, Ref<MujocoModel> &r_model, String &r_log) {
	ImportContext ctx;
	ctx.kind = p_kind;
	ctx.source = p_source;
	ctx.source_abs = ProjectSettings::get_singleton()->globalize_path(p_source);
	ctx.base_dir = ctx.source_abs.get_base_dir();
	ctx.visual_meshes = p_options.get("visual_meshes", true);
	ctx.concave_collision = p_options.get("concave_collision", 0);
	PackedStringArray roots = p_options.get("package_roots", PackedStringArray());
	for (const String &r : roots) {
		ctx.package_roots.push_back(ProjectSettings::get_singleton()->globalize_path(r).simplify_path());
	}
	ctx.info(vformat("source %s (%s)", p_source, p_kind == SourceKind::URDF ? "URDF" : "MJCF"));
	if (ctx.concave_collision != 0) {
		ctx.warn("concave_collision = DECOMPOSE is not implemented yet (later milestone); using HULL.");
	}

	String text = FileAccess::get_file_as_string(ctx.source_abs);
	char err[1024] = "";
	mjSpec *spec = nullptr;
	if (p_kind == SourceKind::URDF) {
		if (!xml_root_is(text, "robot")) {
			r_log = "not a URDF file (root element isn't <robot>)";
			return ERR_FILE_UNRECOGNIZED;
		}
		if (ctx.visual_meshes) {
			text = urdf_keep_visuals(text);
		}
		spec = mj_parseXMLString(text.utf8().get_data(), nullptr, err, sizeof(err));
	} else {
		if (!xml_root_is(text, "mujoco")) {
			r_log = "not a MuJoCo file (root element isn't <mujoco>); skipped";
			return ERR_FILE_UNRECOGNIZED;
		}
		spec = mj_parseXML(ctx.source_abs.utf8().get_data(), nullptr, err, sizeof(err));
		// mju_getXMLDependencies fills a std::vector<std::string> across the library boundary,
		// which isn't safe (DECISIONS.md D14), so includes are listed with a scan of our own.
		PackedStringArray includes;
		list_includes(ctx.source_abs, includes, 0);
		for (const String &inc : includes) {
			ctx.info("includes " + inc);
		}
	}
	if (!spec) {
		r_log = String::utf8(err);
		return ERR_PARSE_ERROR;
	}

	if (p_kind == SourceKind::URDF) {
		// MuJoCo's URDF reader fuses static links into their parents, which removes their names
		// (e.g. tool0, camera_link). Kept unless the import option asks for MuJoCo's default (SPEC §5.1).
		spec->compiler.fusestatic = (bool)p_options.get("fuse_static", false);
		ctx.info(vformat("fuse_static %s", spec->compiler.fusestatic ? "on" : "off"));
	}
	String meshdir = String::utf8(mjs_getString(spec->compiler.meshdir));
	String texturedir = String::utf8(mjs_getString(spec->compiler.texturedir));
	bool strip = spec->strippath;

	// Convert unsupported meshes and collect every file into the file set.
	std::vector<mjsElement *> meshes;
	for (mjsElement *e = mjs_firstElement(spec, mjOBJ_MESH); e; e = mjs_nextElement(spec, e)) {
		meshes.push_back(e);
	}
	Array godot_visuals;
	int visual_body_counter = 0;
	for (mjsElement *e : meshes) {
		mjsMesh *mesh = mjs_asMesh(e);
		String file = String::utf8(mjs_getString(mesh->file));
		if (file.is_empty()) {
			continue;
		}
		String abs = resolve_path(ctx, file, meshdir, strip);
		if (abs.is_empty()) {
			break;
		}
		String mesh_name = spec_name(e);
		if (is_mujoco_mesh_format(abs.get_extension())) {
			String key = add_file(ctx, abs, "meshes");
			if (key.is_empty()) {
				break;
			}
			mjs_setString(mesh->file, key.utf8().get_data());
			continue;
		}

		// Unsupported format (Collada, glTF, ...): use Godot's importers (SPEC §5.1.1).
		String res_path = to_res_path(abs);
		if (res_path.is_empty()) {
			ctx.error = vformat("Mesh '%s' (%s) is in a format MuJoCo can't read, and is outside the project, so Godot can't import it either. Move its package inside the project.", mesh_name, abs);
			break;
		}
		Ref<PackedScene> scene = ResourceLoader::get_singleton()->load(res_path, "PackedScene");
		if (scene.is_null()) {
			ctx.error = vformat("Mesh '%s': Godot could not import %s.", mesh_name, res_path);
			break;
		}
		std::vector<mjsElement *> collision_users, visual_users;
		for (mjsElement *ge = mjs_firstElement(spec, mjOBJ_GEOM); ge; ge = mjs_nextElement(spec, ge)) {
			mjsGeom *g = mjs_asGeom(ge);
			if (g->type == mjGEOM_MESH && String::utf8(mjs_getString(g->meshname)) == mesh_name) {
				if (g->contype == 0 && g->conaffinity == 0) {
					visual_users.push_back(ge);
				} else {
					collision_users.push_back(ge);
				}
			}
		}
		if (!collision_users.empty()) {
			Node *root = scene->instantiate();
			PackedVector3Array verts;
			PackedInt32Array faces;
			collect_triangles(root, Transform3D(), verts, faces);
			memdelete(root);
			if (verts.is_empty()) {
				ctx.error = vformat("Mesh '%s': %s contains no triangles.", mesh_name, res_path);
				break;
			}
			String obj = obj_from_triangles(verts, faces);
			String key = unique_key(ctx, "meshes", abs.get_file().get_basename() + ".obj");
			ctx.files[key] = obj.to_utf8_buffer();
			mjs_setString(mesh->file, key.utf8().get_data());
			ctx.info(vformat("converted collision mesh '%s': %s -> %s (%d vertices, %d triangles; convex hull in MuJoCo)", mesh_name, res_path, key, verts.size(), faces.size() / 3));
		}
		for (mjsElement *ge : visual_users) {
			mjsGeom *g = mjs_asGeom(ge);
			if (ctx.visual_meshes) {
				mjsBody *body = mjs_getParent(ge);
				Transform3D pose = element_local_pose(spec, g);
				// With fusestatic (MuJoCo's default for URDF), bodies without joints may be merged
				// into their parent at compile time; attach the visual to the nearest body that
				// moves on its own. Its pose relative to that body is constant either way.
				mjsBody *world = mjs_findBody(spec, "world");
				while (spec->compiler.fusestatic && body != world && !mjs_firstChild(body, mjOBJ_JOINT, 0)) {
					pose = element_local_pose(spec, body) * pose;
					body = mjs_getParent(body->element);
				}
				String body_name = body == world ? String("world") : spec_name(body->element);
				if (body_name.is_empty()) {
					body_name = vformat("__visual_body%d", visual_body_counter++);
					mjs_setName(body->element, body_name.utf8().get_data());
				}
				pose.basis = pose.basis * Basis().scaled(Vector3(mesh->scale[0], mesh->scale[1], mesh->scale[2]));
				Dictionary v;
				v["body"] = body_name;
				v["transform"] = pose;
				v["scene"] = scene;
				v["group"] = g->group;
				godot_visuals.push_back(v);
				ctx.info(vformat("visual mesh '%s' on body '%s': %s, drawn by Godot", mesh_name, body_name, res_path));
			} else {
				ctx.info(vformat("visual mesh '%s' dropped (visual_meshes is off)", mesh_name));
			}
			mjs_delete(spec, ge);
		}
		if (collision_users.empty()) {
			mjs_delete(spec, e);
		}
	}

	if (ctx.error.is_empty()) {
		for (mjsElement *e = mjs_firstElement(spec, mjOBJ_TEXTURE); e && ctx.error.is_empty(); e = mjs_nextElement(spec, e)) {
			mjsTexture *t = mjs_asTexture(e);
			String file = String::utf8(mjs_getString(t->file));
			if (!file.is_empty()) {
				String key = add_file(ctx, resolve_path(ctx, file, texturedir, strip), "textures");
				mjs_setString(t->file, key.utf8().get_data());
			}
			for (int i = 0; const char *cf = mjs_getInStringVec(t->cubefiles, i); i++) {
				if (cf[0] && ctx.error.is_empty()) {
					String key = add_file(ctx, resolve_path(ctx, String::utf8(cf), texturedir, strip), "textures");
					mjs_setInStringVec(t->cubefiles, i, key.utf8().get_data());
				}
			}
		}
		for (mjsElement *e = mjs_firstElement(spec, mjOBJ_HFIELD); e && ctx.error.is_empty(); e = mjs_nextElement(spec, e)) {
			mjsHField *h = mjs_asHField(e);
			String file = String::utf8(mjs_getString(h->file));
			if (!file.is_empty()) {
				String key = add_file(ctx, resolve_path(ctx, file, meshdir, strip), "hfields");
				mjs_setString(h->file, key.utf8().get_data());
			}
		}
		for (mjsElement *e = mjs_firstElement(spec, mjOBJ_SKIN); e && ctx.error.is_empty(); e = mjs_nextElement(spec, e)) {
			mjsSkin *sk = mjs_asSkin(e);
			String file = String::utf8(mjs_getString(sk->file));
			if (!file.is_empty()) {
				String key = add_file(ctx, resolve_path(ctx, file, meshdir, strip), "skins");
				mjs_setString(sk->file, key.utf8().get_data());
			}
		}
	}
	if (!ctx.error.is_empty()) {
		mj_deleteSpec(spec);
		r_log = String("\n").join(ctx.log) + "\nERROR: " + ctx.error;
		return ERR_FILE_NOT_FOUND;
	}

	// URDF collision geoms go to group 3, like Menagerie models, so the default visual_groups
	// (0-2) draw only the <visual> elements (DECISIONS.md D15).
	if (p_kind == SourceKind::URDF && ctx.visual_meshes) {
		int moved = 0;
		for (mjsElement *ge = mjs_firstElement(spec, mjOBJ_GEOM); ge; ge = mjs_nextElement(spec, ge)) {
			mjsGeom *g = mjs_asGeom(ge);
			if ((g->contype != 0 || g->conaffinity != 0) && g->group == 0) {
				g->group = 3;
				moved++;
			}
		}
		ctx.info(vformat("%d URDF collision geoms moved to group 3", moved));
	}

	mjs_setString(spec->compiler.meshdir, "");
	mjs_setString(spec->compiler.texturedir, "");
	spec->strippath = 0;

	// Compile against the file set: validates the model and is required by mj_saveXMLString.
	mjVFS vfs;
	mj_defaultVFS(&vfs);
	Array keys = ctx.files.keys();
	for (int i = 0; i < keys.size(); i++) {
		String k = keys[i];
		PackedByteArray data = ctx.files[k];
		mj_addBufferVFS(&vfs, k.utf8().get_data(), data.ptr(), (int)data.size());
	}
	mjModel *m = mj_compile(spec, &vfs);
	if (!m) {
		r_log = String("\n").join(ctx.log) + "\nERROR: MuJoCo compile error: " + String::utf8(mjs_getError(spec));
		mj_deleteSpec(spec);
		mj_deleteVFS(&vfs);
		return ERR_PARSE_ERROR;
	}
	ctx.info(vformat("compiled: nbody=%d njnt=%d ngeom=%d nmesh=%d nu=%d nkey=%d", (int64_t)m->nbody, (int64_t)m->njnt, (int64_t)m->ngeom, (int64_t)m->nmesh, (int64_t)m->nu, (int64_t)m->nkey));
	mj_deleteModel(m);
	int n = mj_saveXMLString(spec, nullptr, 0, err, sizeof(err));
	std::vector<char> buf(n > 0 ? n + 1 : 1);
	int sr = n > 0 ? mj_saveXMLString(spec, buf.data(), n + 1, err, sizeof(err)) : -1;
	mj_deleteSpec(spec);
	mj_deleteVFS(&vfs);
	if (sr != 0) {
		r_log = String("\n").join(ctx.log) + "\nERROR: could not write MJCF: " + String::utf8(err);
		return ERR_CANT_CREATE;
	}

	r_model.instantiate();
	r_model->set_files(ctx.files);
	r_model->set_mjcf(String::utf8(buf.data()));
	r_model->set_godot_visuals(godot_visuals);
	r_model->set_default_up_axis(p_options.get("default_up_axis", 0));
	String verr = r_model->validate();
	if (!verr.is_empty()) {
		r_log = String("\n").join(ctx.log) + "\nERROR: the imported model doesn't reload: " + verr;
		return ERR_PARSE_ERROR;
	}
	ctx.info(vformat("%d files, %d Godot-side visuals", ctx.files.size(), godot_visuals.size()));
	r_log = String("\n").join(ctx.log);
	r_model->set_import_log(r_log);
	return OK;
}

// ---------------------------------------------------------------------------------------------
// Import plugins

TypedArray<Dictionary> MujocoImportPluginBase::_get_import_options(const String &p_path, int32_t p_preset_index) const {
	TypedArray<Dictionary> opts;
	auto add = [&](const String &name, const Variant &def, PropertyHint hint, const String &hint_string) {
		Dictionary d;
		d["name"] = name;
		d["default_value"] = def;
		d["property_hint"] = hint;
		d["hint_string"] = hint_string;
		opts.push_back(d);
	};
	add("package_roots", ProjectSettings::get_singleton()->get_setting("physics/mujoco/package_roots", PackedStringArray()), PROPERTY_HINT_NONE, "");
	add("concave_collision", 0, PROPERTY_HINT_ENUM, "Hull,Decompose");
	add("default_up_axis", 0, PROPERTY_HINT_ENUM, "Z,Y");
	add("visual_meshes", true, PROPERTY_HINT_NONE, "");
	if (kind() == SourceKind::URDF) {
		add("fuse_static", false, PROPERTY_HINT_NONE, "");
	}
	return opts;
}

Error MujocoImportPluginBase::_import(const String &p_source_file, const String &p_save_path, const Dictionary &p_options,
		const TypedArray<String> &p_platform_variants, const TypedArray<String> &p_gen_files) const {
	Ref<MujocoModel> model;
	String log;
	Error e = import_model_file(p_source_file, kind(), p_options, model, log);
	if (e != OK) {
		UtilityFunctions::push_error(vformat("MuJoCo import of %s failed:\n%s", p_source_file, log));
		return e;
	}
	UtilityFunctions::print_verbose("MuJoCo import of ", p_source_file, ":\n", log);
	return ResourceSaver::get_singleton()->save(model, p_save_path + String(".res"), ResourceSaver::FLAG_COMPRESS);
}

PackedStringArray MujocoMJCFImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("mjcf");
	if ((bool)ProjectSettings::get_singleton()->get_setting("physics/mujoco/import_xml", false)) {
		e.push_back("xml");
	}
	return e;
}

PackedStringArray MujocoURDFImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("urdf");
	return e;
}

// SPEC §9.2: replaces the concave collision shapes under the selected nodes with convex pieces,
// cached in the scene as resources.
void MujocoEditorPlugin::_decompose_selection() {
	EditorInterface *ei = EditorInterface::get_singleton();
	TypedArray<Node> selected = ei->get_selection()->get_selected_nodes();
	int replaced = 0;
	for (int i = 0; i < selected.size(); i++) {
		replaced += MujocoConvexDecomposition::decompose_tree(Object::cast_to<Node>(selected[i]), Ref<MeshConvexDecompositionSettings>());
	}
	if (replaced > 0) {
		ei->mark_scene_as_unsaved();
	}
	UtilityFunctions::print(vformat("MuJoCo: decomposed %d concave collision shape(s) into convex pieces.", replaced));
}

void MujocoEditorPlugin::_notification(int p_what) {
	if (p_what == NOTIFICATION_ENTER_TREE) {
		mjcf_importer.instantiate();
		urdf_importer.instantiate();
		add_import_plugin(mjcf_importer);
		add_import_plugin(urdf_importer);
		add_tool_menu_item("MuJoCo: Decompose Concave Collision Shapes", callable_mp(this, &MujocoEditorPlugin::_decompose_selection));
		inspector = Ref<MujocoInspectorPlugin>(memnew(MujocoInspectorPlugin));
		add_inspector_plugin(inspector);
	} else if (p_what == NOTIFICATION_EXIT_TREE) {
		remove_import_plugin(mjcf_importer);
		remove_import_plugin(urdf_importer);
		remove_tool_menu_item("MuJoCo: Decompose Concave Collision Shapes");
		remove_inspector_plugin(inspector);
		inspector.unref();
		mjcf_importer.unref();
		urdf_importer.unref();
	}
}

} // namespace godot_mujoco
