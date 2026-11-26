#include "mujoco_importer.h"
#include "mujoco_editor_tools.h"
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>

#include "mj_util.h"
#include "mujoco_decomposition.h"
#include "mujoco_inspector.h"
#include "mujoco_attachment_3d.h"
#include "mujoco_model_3d.h"
#include "mujoco_visuals.h"

#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/concave_polygon_shape3d.hpp>
#include <godot_cpp/classes/editor_scene_post_import_plugin.hpp>
#include <godot_cpp/classes/undo_redo.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>

#include <godot_cpp/classes/editor_selection.hpp>

#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/editor_file_system.hpp>
#include <godot_cpp/classes/editor_file_system_directory.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <cstring>
#include <functional>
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
	HashMap<String, String> package_dirs; // found without roots, per package name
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

// The file at p_path, or one in the same folder whose name differs only in case (models made on
// Windows or macOS often reference Link.STL for link.stl), or "".
static String existing_path(const String &p_path) {
	if (FileAccess::file_exists(p_path)) {
		return p_path;
	}
	Ref<DirAccess> da = DirAccess::open(p_path.get_base_dir());
	String want = p_path.get_file().to_lower();
	for (const String &f : da.is_valid() ? da->get_files() : PackedStringArray()) {
		if (f.to_lower() == want) {
			return p_path.get_base_dir().path_join(f);
		}
	}
	return String();
}

static String package_xml_name(const String &p_dir) {
	String text = FileAccess::get_file_as_string(p_dir.path_join("package.xml"));
	int a = text.find("<name>");
	int b = a >= 0 ? text.find("</name>", a) : -1;
	return b > a ? text.substr(a + 6, b - a - 6).strip_edges() : String();
}

// Finds a ROS package's folder for package:// URLs without configured roots, the way a downloaded
// robot description is laid out: walking up from the file to the project folder, a folder named
// like the package, a folder of that name next to one, or a folder whose package.xml names it.
static String find_package_dir(ImportContext &ctx, const String &p_pkg) {
	if (const String *cached = ctx.package_dirs.getptr(p_pkg)) {
		return *cached;
	}
	String project = ProjectSettings::get_singleton()->globalize_path("res://").simplify_path();
	String found;
	for (String dir = ctx.base_dir; found.is_empty(); dir = dir.get_base_dir()) {
		if (dir.get_file() == p_pkg || package_xml_name(dir) == p_pkg) {
			found = dir;
			break;
		}
		Ref<DirAccess> da = DirAccess::open(dir);
		if (da.is_valid()) {
			for (const String &sub : da->get_directories()) {
				String c = dir.path_join(sub);
				if (sub == p_pkg || package_xml_name(c) == p_pkg) {
					found = c;
					break;
				}
			}
		}
		if (dir.simplify_path() == project || dir.get_base_dir() == dir || !dir.begins_with(project)) {
			break;
		}
	}
	if (!found.is_empty()) {
		ctx.info(vformat("package '%s' found at %s", p_pkg, found));
	}
	ctx.package_dirs[p_pkg] = found;
	return found;
}

// Resolves a file reference the way MuJoCo does (relative to the model file and the asset
// directory), plus package:// URLs against the package roots (SPEC §5.1).
static String resolve_path(ImportContext &ctx, const String &p_file, const String &p_dir, bool p_strip) {
	String f = p_file;
	if (f.begins_with("package://")) {
		String rest = f.substr(10);
		String pkg = rest.get_slice("/", 0);
		String inner = rest.substr(pkg.length() + 1);
		for (const String &root : ctx.package_roots) {
			String a = existing_path(root.path_join(rest));
			if (!a.is_empty()) {
				return a;
			}
			if (root.get_file() == pkg) {
				String b = existing_path(root.path_join(inner));
				if (!b.is_empty()) {
					return b;
				}
			}
		}
		String found = find_package_dir(ctx, pkg);
		String in_found = found.is_empty() ? String() : existing_path(found.path_join(inner));
		if (!in_found.is_empty()) {
			return in_found;
		}
		ctx.error = vformat("Cannot resolve '%s': package '%s' isn't a folder above the file, a folder next to one, or a folder with a package.xml naming it, inside the project; and no package root contains it (import option package_roots, Project Setting physics/mujoco/package_roots).", p_file, pkg);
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

// STL files come in two encodings and MuJoCo reads only the binary one. ASCII ones start with "solid";
// so may binary headers, but then the size matches the triangle count.
static bool stl_is_ascii(const PackedByteArray &p_data) {
	int64_t n = p_data.size();
	int64_t i = 0;
	while (i < n && (p_data[i] == ' ' || p_data[i] == '\t' || p_data[i] == '\r' || p_data[i] == '\n')) {
		i++;
	}
	if (n - i < 5 || memcmp(p_data.ptr() + i, "solid", 5) != 0) {
		return false;
	}
	if (n >= 84) {
		uint32_t count = p_data.decode_u32(80);
		if ((int64_t)84 + (int64_t)50 * count == n) {
			return false;
		}
	}
	return true;
}

static PackedByteArray stl_ascii_to_binary(const PackedByteArray &p_data) {
	String text = p_data.get_string_from_utf8();
	if (text.is_empty()) {
		text = p_data.get_string_from_ascii();
	}
	PackedStringArray tok = text.replace("\t", " ").replace("\r", " ").replace("\n", " ").split(" ", false);
	std::vector<float> tri; // per facet: normal, then 3 vertices
	float normal[3] = { 0, 0, 0 };
	std::vector<float> verts;
	for (int64_t i = 0; i < tok.size(); i++) {
		const String &t = tok[i];
		if (t == "normal" && i + 3 < tok.size()) {
			for (int k = 0; k < 3; k++) {
				normal[k] = tok[i + 1 + k].to_float();
			}
			i += 3;
		} else if (t == "vertex" && i + 3 < tok.size()) {
			for (int k = 0; k < 3; k++) {
				verts.push_back(tok[i + 1 + k].to_float());
			}
			i += 3;
		} else if (t == "endfacet") {
			if (verts.size() == 9) {
				tri.insert(tri.end(), normal, normal + 3);
				tri.insert(tri.end(), verts.begin(), verts.end());
			}
			verts.clear();
		}
	}
	uint32_t count = (uint32_t)(tri.size() / 12);
	PackedByteArray out;
	if (count == 0) {
		return out;
	}
	out.resize(84 + 50 * (int64_t)count);
	memset(out.ptrw(), 0, 84);
	memcpy(out.ptrw(), "binary STL converted by godot-mujoco", 36);
	out.encode_u32(80, count);
	for (uint32_t f = 0; f < count; f++) {
		uint8_t *w = out.ptrw() + 84 + 50 * (int64_t)f;
		memcpy(w, tri.data() + 12 * f, 48);
		w[48] = w[49] = 0;
	}
	return out;
}

// Reads a file into the file set; returns its VFS key, or "" on error.
static String add_file(ImportContext &ctx, const String &p_abs, const String &p_folder) {
	if (ctx.key_for_path.has(p_abs)) {
		return ctx.key_for_path[p_abs];
	}
	String path = existing_path(p_abs);
	if (path.is_empty()) {
		ctx.error = "File not found: " + p_abs;
		return String();
	}
	if (path != p_abs) {
		ctx.info(vformat("%s: using %s (the names differ in case)", p_abs.get_file(), path.get_file()));
	}
	PackedByteArray data = FileAccess::get_file_as_bytes(path);
	if (path.get_extension().to_lower() == "stl" && stl_is_ascii(data)) {
		int64_t before = data.size();
		data = stl_ascii_to_binary(data);
		if (data.is_empty()) {
			ctx.error = "Could not read the ASCII STL file " + path;
			return String();
		}
		ctx.info(vformat("%s: ASCII STL converted to binary (%d -> %d bytes; MuJoCo reads binary STL only)", path.get_file(), before, data.size()));
	}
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
	lines.push_back("# converted by godot-mujoco from a Godot scene");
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

// The root element's name of an XML document, skipping its declaration, comments and DOCTYPE.
static String xml_root_name(const String &p_text) {
	int i = 0;
	while ((i = p_text.find("<", i)) >= 0) {
		if (p_text.substr(i, 4) == "<!--") {
			int e = p_text.find("-->", i + 4);
			if (e < 0) {
				return String();
			}
			i = e + 3;
			continue;
		}
		if (p_text.substr(i, 2) == "<?" || p_text.substr(i, 2) == "<!") {
			int e = p_text.find(">", i);
			if (e < 0) {
				return String();
			}
			i = e + 1;
			continue;
		}
		int j = i + 1;
		while (j < p_text.length()) {
			char32_t c = p_text[j];
			if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '>' || c == '/') {
				break;
			}
			j++;
		}
		return p_text.substr(i + 1, j - i - 1);
	}
	return String();
}

static bool xml_root_is(const String &p_text, const String &p_tag) {
	return xml_root_name(p_text) == p_tag;
}

String xml_file_root(const String &p_path) {
	Ref<FileAccess> f = FileAccess::open(p_path, FileAccess::READ);
	if (f.is_null()) {
		return String();
	}
	// The root is near the top; licence comments can be long.
	PackedByteArray head = f->get_buffer(MIN((int64_t)f->get_length(), (int64_t)65536));
	return xml_root_name(head.get_string_from_utf8());
}

// Whether another MJCF file near p_abs (in its folder or its parent folder's tree) includes it.
bool mjcf_is_included(const String &p_abs) {
	String target = p_abs.simplify_path();
	PackedStringArray dirs;
	dirs.push_back(target.get_base_dir().get_base_dir());
	int scanned = 0;
	while (!dirs.is_empty() && scanned < 2000) {
		String dir = dirs[dirs.size() - 1];
		dirs.remove_at(dirs.size() - 1);
		Ref<DirAccess> da = DirAccess::open(dir);
		if (da.is_null()) {
			continue;
		}
		da->set_include_hidden(false);
		for (const String &sub : da->get_directories()) {
			if (!sub.begins_with(".") && !FileAccess::file_exists(dir.path_join(sub).path_join(".gdignore"))) {
				dirs.push_back(dir.path_join(sub));
			}
		}
		for (const String &file : da->get_files()) {
			String ext = file.get_extension().to_lower();
			String path = dir.path_join(file);
			if ((ext != "xml" && ext != "mjcf") || path == target) {
				continue;
			}
			scanned++;
			PackedStringArray inc;
			list_includes(path, inc, 16); // its direct includes
			for (const String &i : inc) {
				if (i.simplify_path() == target) {
					return true;
				}
			}
		}
	}
	return false;
}

// ---------------------------------------------------------------------------------------------
// Import

// SPEC §5.1.1 concave_collision = DECOMPOSE (DECISIONS.md D43): each collision mesh is split into
// convex pieces with Godot's V-HACD, and each geom using it becomes one geom per piece on the same
// body. The pieces are built from the compiled mesh (MuJoCo's vertices, scaled and centred), so the
// spec is compiled once here; the piece geoms take the original geom's compiled pose.
static void decompose_collision_meshes(ImportContext &ctx, mjSpec *spec) {
	struct Use {
		mjsElement *geom;
		String name;
		bool temp_name;
	};
	std::vector<Use> uses;
	for (mjsElement *ge = mjs_firstElement(spec, mjOBJ_GEOM); ge; ge = mjs_nextElement(spec, ge)) {
		mjsGeom *g = mjs_asGeom(ge);
		if (g->type != mjGEOM_MESH || (g->contype == 0 && g->conaffinity == 0)) {
			continue;
		}
		if (mjs_getFrame(ge)) {
			ctx.warn(vformat("concave_collision: geom '%s' is inside a <frame>; kept as one convex hull.", spec_name(ge)));
			continue;
		}
		// Compiled geom ids don't follow element order: unnamed geoms get a temporary name.
		Use u{ ge, spec_name(ge), false };
		if (u.name.is_empty()) {
			u.name = vformat("__decompose_geom%d", (int64_t)uses.size());
			u.temp_name = true;
			mjs_setName(ge, u.name.utf8().get_data());
		}
		uses.push_back(u);
	}
	if (uses.empty()) {
		return;
	}
	mjVFS vfs;
	mj_defaultVFS(&vfs);
	Array keys = ctx.files.keys();
	for (int i = 0; i < keys.size(); i++) {
		String k = keys[i];
		PackedByteArray data = ctx.files[k];
		mj_addBufferVFS(&vfs, k.utf8().get_data(), data.ptr(), (int)data.size());
	}
	mjModel *m = mj_compile(spec, &vfs);
	mj_deleteVFS(&vfs);
	if (!m) {
		for (Use &u : uses) {
			if (u.temp_name) {
				mjs_setName(u.geom, "");
			}
		}
		return; // the compile below reports the error
	}
	HashMap<int, std::vector<String>> pieces_of; // mesh id -> piece mesh names (empty: keep)
	int split_geoms = 0;
	for (Use &u : uses) {
		int gid = mj_name2id(m, mjOBJ_GEOM, u.name.utf8().get_data());
		if (gid < 0) {
			continue;
		}
		int mid = m->geom_dataid[gid];
		String mesh_name = String::utf8(mj_id2name(m, mjOBJ_MESH, mid));
		if (!pieces_of.has(mid)) {
			PackedVector3Array faces;
			const float *vert = m->mesh_vert + 3 * m->mesh_vertadr[mid];
			const int *face = m->mesh_face + 3 * m->mesh_faceadr[mid];
			for (int f = 0; f < m->mesh_facenum[mid]; f++) {
				for (int k = 0; k < 3; k++) {
					const float *p = vert + 3 * face[3 * f + k];
					faces.push_back(Vector3(p[0], p[1], p[2]));
				}
			}
			std::vector<String> names;
			if (faces.size() >= 12) {
				Ref<ConcavePolygonShape3D> shape;
				shape.instantiate();
				shape->set_faces(faces);
				TypedArray<ConvexPolygonShape3D> pieces = MujocoConvexDecomposition::decompose(shape, Ref<MeshConvexDecompositionSettings>());
				for (int i = 0; pieces.size() > 1 && i < pieces.size(); i++) {
					Ref<ConvexPolygonShape3D> piece = pieces[i];
					PackedVector3Array pts = piece->get_points();
					std::vector<float> data;
					for (const Vector3 &p : pts) {
						data.insert(data.end(), { (float)p.x, (float)p.y, (float)p.z });
					}
					mjsMesh *pm = mjs_addMesh(spec, nullptr);
					String name = vformat("%s__part%d", mesh_name, i);
					mjs_setName(pm->element, name.utf8().get_data());
					mjs_setFloat(pm->uservert, data.data(), (int)data.size());
					names.push_back(name);
				}
			}
			ctx.info(names.empty() ? vformat("collision mesh '%s' is convex enough: kept as one hull", mesh_name)
								   : vformat("collision mesh '%s' decomposed into %d convex pieces", mesh_name, (int64_t)names.size()));
			pieces_of[mid] = names;
		}
		const std::vector<String> &names = pieces_of[mid];
		mjsGeom *g = mjs_asGeom(u.geom);
		if (u.temp_name) {
			mjs_setName(u.geom, "");
		}
		if (names.empty()) {
			continue;
		}
		// Every piece is in the original mesh's compiled frame: give each geom that pose.
		double pos[3], quat[4];
		for (int k = 0; k < 3; k++) {
			pos[k] = m->geom_pos[3 * gid + k];
		}
		for (int k = 0; k < 4; k++) {
			quat[k] = m->geom_quat[4 * gid + k];
		}
		double mass = g->mass;
		bool split_mass = mass > 0;
		mjsBody *body = mjs_getParent(u.geom);
		for (size_t i = 0; i < names.size(); i++) {
			mjsGeom *pg = g;
			if (i > 0) {
				pg = mjs_addGeom(body, mjs_getDefault(u.geom));
				pg->type = mjGEOM_MESH;
				pg->contype = g->contype;
				pg->conaffinity = g->conaffinity;
				pg->condim = g->condim;
				pg->priority = g->priority;
				memcpy(pg->friction, g->friction, sizeof(g->friction));
				pg->solmix = g->solmix;
				memcpy(pg->solref, g->solref, sizeof(g->solref));
				memcpy(pg->solimp, g->solimp, sizeof(g->solimp));
				pg->margin = g->margin;
				pg->gap = g->gap;
				memcpy(pg->surfacevel, g->surfacevel, sizeof(g->surfacevel));
				pg->adhesion = g->adhesion;
				pg->density = g->density;
				pg->typeinertia = g->typeinertia;
				pg->fluid_ellipsoid = g->fluid_ellipsoid;
				memcpy(pg->fluid_coefs, g->fluid_coefs, sizeof(g->fluid_coefs));
				memcpy(pg->rgba, g->rgba, sizeof(g->rgba));
				pg->group = g->group;
				pg->castshadow = g->castshadow;
				mjs_setString(pg->material, mjs_getString(g->material));
				if (!u.temp_name) {
					mjs_setName(pg->element, vformat("%s__part%d", u.name, (int64_t)i).utf8().get_data());
				}
			}
			mjs_setString(pg->meshname, names[i].utf8().get_data());
			memcpy(pg->pos, pos, sizeof(pos));
			memcpy(pg->quat, quat, sizeof(quat));
			pg->alt.type = mjORIENTATION_QUAT;
			if (split_mass) {
				pg->mass = mass / names.size(); // an explicit mass is shared equally
			}
		}
		split_geoms++;
	}
	mj_deleteModel(m);
	// Meshes no geom uses any more (all their users were split) are removed.
	for (KeyValue<int, std::vector<String>> &kv : pieces_of) {
		if (kv.value.empty()) {
			continue;
		}
		String base = kv.value[0].get_slice("__part", 0);
		bool used = false;
		for (mjsElement *ge = mjs_firstElement(spec, mjOBJ_GEOM); ge && !used; ge = mjs_nextElement(spec, ge)) {
			used = String::utf8(mjs_getString(mjs_asGeom(ge)->meshname)) == base;
		}
		mjsElement *me = mjs_findElement(spec, mjOBJ_MESH, base.utf8().get_data());
		if (!used && me) {
			mjs_delete(spec, me);
		}
	}
	ctx.info(vformat("concave_collision = DECOMPOSE: %d collision geoms split", split_geoms));
}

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

	if (ctx.concave_collision != 0) {
		decompose_collision_meshes(ctx, spec);
	}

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

static SourceKind source_kind(const String &p_source, SourceKind p_default, String &r_skip);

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
	String skip;
	if (source_kind(p_path, kind(), skip) == SourceKind::URDF) { // .urdf, or a .xml whose root is <robot>
		add("fuse_static", false, PROPERTY_HINT_NONE, "");
	}
	return opts;
}

// .xml files (D77): MuJoCo models are distributed as .xml, among other XML files. The root element
// decides: <mujoco> is MJCF, <robot> URDF, anything else (ROS package.xml, <mujocoinclude>, ...) isn't
// a model. Fragments that other models include and that aren't models themselves (they don't compile
// alone, or have no bodies or geoms) aren't either. Those files are set to Godot's "skip" importer
// after the import pass, as the Import dock would, and stay plain text files.
static Vector<String> pending_skips;
static Vector<String> pending_skip_reasons;

static void step_aside(const String &p_source, const String &p_reason) {
	if (!pending_skips.has(p_source)) {
		pending_skips.push_back(p_source);
		pending_skip_reasons.push_back(p_reason);
	}
}

void apply_pending_import_skips() {
	if (pending_skips.is_empty()) {
		return;
	}
	Vector<String> files = pending_skips;
	Vector<String> reasons = pending_skip_reasons;
	pending_skips.clear();
	pending_skip_reasons.clear();
	PackedStringArray names;
	for (int i = 0; i < files.size(); i++) {
		Ref<FileAccess> f = FileAccess::open(files[i] + String(".import"), FileAccess::WRITE);
		if (f.is_null()) {
			continue;
		}
		f->store_string("[remap]\n\nimporter=\"skip\"\n");
		f.unref();
		EditorInterface::get_singleton()->get_resource_filesystem()->update_file(files[i]);
		names.push_back(vformat("%s (%s)", files[i].get_file(), reasons[i]));
		UtilityFunctions::print_verbose(vformat("MuJoCo: %s isn't a model (%s): not imported.", files[i], reasons[i]));
	}
	if (!names.is_empty()) {
		UtilityFunctions::print(vformat("MuJoCo: left %d XML file(s) that aren't models as plain files: %s. To import one anyway, pick it in the FileSystem dock and change Import As in the Import dock.",
				names.size(), String(", ").join(names)));
	}
}

// The source kind of a file: by extension, and for .xml by its root element. Empty r_skip: a model.
static SourceKind source_kind(const String &p_source, SourceKind p_default, String &r_skip) {
	if (p_source.get_extension().to_lower() != "xml") {
		return p_default;
	}
	String root = xml_file_root(p_source);
	if (root == "robot") {
		return SourceKind::URDF;
	}
	if (root != "mujoco") {
		r_skip = root.is_empty() ? String("not XML") : vformat("root element <%s>", root);
	}
	return SourceKind::MJCF;
}

// Imports a file for one of the importers: the model, or why it isn't one (r_skip, not an error).
static Error import_for_plugin(const String &p_source, SourceKind p_default, const Dictionary &p_options, Ref<MujocoModel> &r_model, String &r_skip) {
	SourceKind kind = source_kind(p_source, p_default, r_skip);
	if (!r_skip.is_empty()) {
		return OK;
	}
	String log;
	Error e = import_model_file(p_source, kind, p_options, r_model, log);
	bool xml = p_source.get_extension().to_lower() == "xml";
	if (xml && kind == SourceKind::MJCF) {
		const mjModel *ref = e == OK && r_model.is_valid() ? r_model->get_reference_model() : nullptr;
		bool empty = ref && ref->nbody <= 1 && ref->ngeom == 0 && ref->nflex == 0;
		if ((e != OK || empty) && mjcf_is_included(ProjectSettings::get_singleton()->globalize_path(p_source))) {
			r_skip = e != OK ? String("a fragment that another model includes") : String("included by another model, with no bodies of its own");
			r_model.unref();
			return OK;
		}
	}
	if (e != OK) {
		UtilityFunctions::push_error(vformat("MuJoCo import of %s failed:\n%s", p_source, log));
		return e;
	}
	UtilityFunctions::print_verbose("MuJoCo import of ", p_source, ":\n", log);
	return OK;
}

Error MujocoImportPluginBase::_import(const String &p_source_file, const String &p_save_path, const Dictionary &p_options,
		const TypedArray<String> &p_platform_variants, const TypedArray<String> &p_gen_files) const {
	Ref<MujocoModel> model;
	String skip;
	Error e = import_for_plugin(p_source_file, kind(), p_options, model, skip);
	if (e != OK) {
		return e;
	}
	if (!skip.is_empty()) {
		// A placeholder for this pass (Godot reads the destination's dependencies); then "skip".
		step_aside(p_source_file, skip);
		model.instantiate();
	}
	return ResourceSaver::get_singleton()->save(model, p_save_path + String(".res"), ResourceSaver::FLAG_COMPRESS);
}

PackedStringArray MujocoMJCFImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("mjcf");
	if ((bool)ProjectSettings::get_singleton()->get_setting("physics/mujoco/import_xml", true)) {
		e.push_back("xml");
	}
	return e;
}

PackedStringArray MujocoMJCFSceneImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("mjcf");
	if ((bool)ProjectSettings::get_singleton()->get_setting("physics/mujoco/import_xml", true)) {
		e.push_back("xml");
	}
	return e;
}

PackedStringArray MujocoURDFSceneImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("urdf");
	return e;
}

static String node_name_for(const String &p_name) {
	return p_name.validate_node_name().replace("/", "_");
}

Error MujocoSceneImportPluginBase::_import(const String &p_source_file, const String &p_save_path, const Dictionary &p_options,
		const TypedArray<String> &p_platform_variants, const TypedArray<String> &p_gen_files) const {
	Ref<MujocoModel> model;
	String skip;
	Error e = import_for_plugin(p_source_file, kind(), p_options, model, skip);
	if (e != OK) {
		return e;
	}
	if (!skip.is_empty()) {
		step_aside(p_source_file, skip);
		Ref<PackedScene> placeholder;
		placeholder.instantiate();
		Node3D *empty = memnew(Node3D);
		placeholder->pack(empty);
		memdelete(empty);
		return ResourceSaver::get_singleton()->save(placeholder, p_save_path + String(".scn"), ResourceSaver::FLAG_COMPRESS);
	}
	const mjModel *ref = model->get_reference_model();
	ERR_FAIL_NULL_V_MSG(ref, ERR_PARSE_ERROR, "MuJoCo scene import: " + model->get_reference_error());

	MujocoModel3D *root = memnew(MujocoModel3D);
	root->set_name(node_name_for(p_source_file.get_file().get_basename()));
	root->set_model(model);
	root->set_up_axis(model->get_default_up_axis());
	root->set_visuals(MujocoModel3D::VISUALS_NONE); // the scene's own nodes draw the model

	// One attachment per body that has visuals, nested like the bodies.
	std::vector<MujocoAttachment3D *> attachment(ref->nbody, nullptr);
	std::function<MujocoAttachment3D *(int)> attachment_for = [&](int b) -> MujocoAttachment3D * {
		if (attachment[b]) {
			return attachment[b];
		}
		MujocoAttachment3D *a = memnew(MujocoAttachment3D);
		String name = b == 0 ? String("world") : String::utf8(mj_id2name(ref, mjOBJ_BODY, b));
		a->set_name(node_name_for(name.begins_with("__") ? vformat("body_%d", b) : name));
		a->set_body(name);
		Node *parent = (b == 0 || ref->body_parentid[b] == 0) ? (Node *)root : (Node *)attachment_for(ref->body_parentid[b]);
		parent->add_child(a, true);
		a->set_owner(root);
		attachment[b] = a;
		return a;
	};

	VisualMeshCache cache;
	int visuals = 0;
	for (int g = 0; g < ref->ngeom; g++) {
		int group = ref->geom_group[g];
		if (group < 0 || group > 2) {
			continue; // the default visual_groups (0-2)
		}
		const float *rgba = ref->geom_rgba + 4 * g;
		int matid = ref->geom_matid[g];
		float alpha = (matid >= 0 && rgba[0] == 0.5f && rgba[1] == 0.5f && rgba[2] == 0.5f && rgba[3] == 1.0f) ? ref->mat_rgba[4 * matid + 3] : rgba[3];
		Transform3D extra;
		Ref<Mesh> mesh = visual_mesh_for_geom(ref, g, "", model.ptr(), extra);
		if (mesh.is_null() || alpha <= 0.0f) {
			continue;
		}
		MeshInstance3D *mi = memnew(MeshInstance3D);
		String gname = String::utf8(mj_id2name(ref, mjOBJ_GEOM, g));
		mi->set_name(node_name_for(gname.begins_with("__") ? vformat("geom_%d", g) : gname));
		mi->set_mesh(mesh);
		mi->set_surface_override_material(0, visual_material_for_geom(ref, g, "", cache));
		mi->set_transform(xform_from_quat(ref->geom_pos + 3 * g, ref->geom_quat + 4 * g) * extra);
		MujocoAttachment3D *a = attachment_for(ref->geom_bodyid[g]);
		a->add_child(mi, true);
		mi->set_owner(root);
		visuals++;
	}
	// Godot-side visuals recorded by the importer (e.g. Collada meshes of a URDF), as scene instances.
	Array gv = model->get_godot_visuals();
	for (int i = 0; i < gv.size(); i++) {
		Dictionary v = gv[i];
		Ref<PackedScene> scene = v.get("scene", Variant());
		String body = v.get("body", "");
		int b = body == "world" ? 0 : mj_name2id(ref, mjOBJ_BODY, body.utf8().get_data());
		if (scene.is_null() || b < 0) {
			continue;
		}
		Node3D *n = Object::cast_to<Node3D>(scene->instantiate(PackedScene::GEN_EDIT_STATE_INSTANCE));
		if (!n) {
			continue;
		}
		n->set_transform(v.get("transform", Transform3D()));
		attachment_for(b)->add_child(n, true);
		n->set_owner(root);
		visuals++;
	}
	model->set_godot_visuals(Array()); // drawn by the scene's own nodes now
	Ref<PackedScene> packed;
	packed.instantiate();
	Error pe = packed->pack(root);
	memdelete(root);
	ERR_FAIL_COND_V(pe != OK, pe);
	UtilityFunctions::print_verbose(vformat("MuJoCo scene import of %s: %d visual nodes.", p_source_file, visuals));
	return ResourceSaver::get_singleton()->save(packed, p_save_path + String(".scn"), ResourceSaver::FLAG_COMPRESS);
}

PackedStringArray MujocoURDFImportPlugin::_get_recognized_extensions() const {
	PackedStringArray e;
	e.push_back("urdf");
	return e;
}

// SPEC §9.2: replaces the concave collision shapes under the selected nodes with convex pieces,
// cached in the scene as resources. One undoable action: the first piece replaces the shape, the
// others are new CollisionShape3D siblings.
void MujocoEditorPlugin::_decompose_selection() {
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *scene_root = ei->get_edited_scene_root();
	TypedArray<Node> selected = ei->get_selection()->get_selected_nodes();
	std::vector<CollisionShape3D *> found;
	for (int i = 0; i < selected.size(); i++) {
		std::vector<Node *> stack = { Object::cast_to<Node>(selected[i]) };
		while (!stack.empty()) {
			Node *n = stack.back();
			stack.pop_back();
			if (!n) {
				continue;
			}
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(n);
			if (cs && Object::cast_to<ConcavePolygonShape3D>(cs->get_shape().ptr()) && std::find(found.begin(), found.end(), cs) == found.end()) {
				found.push_back(cs);
			}
			for (int c = 0; c < n->get_child_count(); c++) {
				stack.push_back(n->get_child(c));
			}
		}
	}
	EditorUndoRedoManager *ur = get_undo_redo();
	int replaced = 0;
	bool open = false;
	for (CollisionShape3D *cs : found) {
		TypedArray<ConvexPolygonShape3D> pieces = MujocoConvexDecomposition::decompose(cs->get_shape(), Ref<MeshConvexDecompositionSettings>());
		Node *parent = cs->get_parent();
		if (pieces.is_empty() || !parent) {
			continue;
		}
		if (!open) {
			ur->create_action("Decompose Concave Collision Shapes", UndoRedo::MERGE_DISABLE, scene_root);
			open = true;
		}
		ur->add_do_property(cs, "shape", pieces[0]);
		ur->add_undo_property(cs, "shape", cs->get_shape());
		for (int i = 1; i < pieces.size(); i++) {
			CollisionShape3D *piece = memnew(CollisionShape3D);
			piece->set_name(String(cs->get_name()) + "_" + itos(i));
			piece->set_shape(pieces[i]);
			piece->set_transform(cs->get_transform());
			ur->add_do_method(parent, "add_child", piece, true);
			ur->add_do_method(parent, "move_child", piece, cs->get_index() + i);
			ur->add_do_method(piece, "set_owner", cs->get_owner());
			ur->add_do_reference(piece);
			ur->add_undo_method(parent, "remove_child", piece);
		}
		replaced++;
	}
	if (open) {
		ur->commit_action();
	}
	UtilityFunctions::print(vformat("MuJoCo: decomposed %d concave collision shape(s) into convex pieces.", replaced));
}

// SPEC §9.2: an import option on 3D scenes (glTF, Collada, FBX, ...) that decomposes their concave
// collision shapes (e.g. from -col nodes) at import time, so MuJoCo collides with the real shape.
void MujocoScenePostImportPlugin::_get_import_options(const String &p_path) {
	add_import_option_advanced(Variant::BOOL, "mujoco/decompose_concave_collision", false);
}

void MujocoScenePostImportPlugin::_post_process(Node *p_scene) {
	if ((bool)get_option_value("mujoco/decompose_concave_collision")) {
		int n = MujocoConvexDecomposition::decompose_tree(p_scene, Ref<MeshConvexDecompositionSettings>());
		UtilityFunctions::print_verbose(vformat("MuJoCo: decomposed %d concave collision shape(s) at import.", n));
	}
}

// The 3D editor viewports' structure (Node3DEditorViewport): a SubViewportContainer holding the
// SubViewport, and a sibling "surface" Control that takes the input and the drops. The overlay goes
// under the surface's own children (its menus), filling it.
void MujocoEditorPlugin::_attach_viewport_tools() {
	_detach_viewport_tools();
	for (int i = 0; i < 4; i++) {
		SubViewport *vp = EditorInterface::get_singleton()->get_editor_viewport_3d(i);
		SubViewportContainer *container = vp ? Object::cast_to<SubViewportContainer>(vp->get_parent()) : nullptr;
		Node *editor_viewport = container ? container->get_parent() : nullptr;
		Control *surface = nullptr;
		for (int c = 0; editor_viewport && c < editor_viewport->get_child_count(); c++) {
			Node *n = editor_viewport->get_child(c);
			if (n != container && n->get_class() == "Control") {
				surface = Object::cast_to<Control>(n);
				break;
			}
		}
		if (!surface) {
			UtilityFunctions::print_verbose("MuJoCo: no surface found in 3D editor viewport ", i, "; dropping models there is unavailable.");
			continue;
		}
		MujocoViewportDrop *drop = memnew(MujocoViewportDrop);
		drop->setup(vp, container, this);
		surface->add_child(drop);
		surface->move_child(drop, 0);
		viewport_tools.push_back(ObjectID(drop->get_instance_id()));
	}
}

void MujocoEditorPlugin::_detach_viewport_tools() {
	for (ObjectID id : viewport_tools) {
		if (Node *n = Object::cast_to<Node>(ObjectDB::get_instance(id))) {
			n->queue_free();
		}
	}
	viewport_tools.clear();
}

bool MujocoEditorPlugin::_handles(Object *p_object) const {
	return Object::cast_to<MujocoModel3D>(p_object) != nullptr;
}

void MujocoEditorPlugin::_edit(Object *p_object) {
	MujocoModel3D *m = Object::cast_to<MujocoModel3D>(p_object);
	edited_model = m ? ObjectID(m->get_instance_id()) : ObjectID();
}

// Clicking a body of the selected MujocoModel3D highlights it and selects it in the inspector's
// body tree (D76). The click goes on to the viewport: selection works as before; handles first.
int32_t MujocoEditorPlugin::_forward_3d_gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) {
	Ref<InputEventMouseButton> mb = p_event;
	MujocoModel3D *node = Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(edited_model));
	MujocoJointGizmoPlugin *gizmo = Object::cast_to<MujocoJointGizmoPlugin>(joint_gizmo.ptr());
	if (mb.is_null() || !mb->is_pressed() || mb->get_button_index() != MOUSE_BUTTON_LEFT || mb->is_shift_pressed() || mb->is_alt_pressed() || mb->is_command_or_control_pressed() || !node || !gizmo) {
		return AFTER_GUI_INPUT_PASS;
	}
	if (!MujocoJointGizmoPlugin::is_selected(node) || MujocoJointGizmoPlugin::over_handle(node, p_camera, mb->get_position())) {
		return AFTER_GUI_INPUT_PASS;
	}
	int body = MujocoJointGizmoPlugin::body_at(node, p_camera, mb->get_position());
	if (body >= 0) {
		gizmo->set_highlight(node, body, -1);
	}
	return AFTER_GUI_INPUT_PASS;
}

// Model files that were in the project before the importers were (the addon was just installed, a
// new project's first start, import_xml turned on) are known to Godot as plain files, and it doesn't
// look at them again until they change (D77). Once the scan is over, they're imported.
void MujocoEditorPlugin::_catch_up_imports() {
	EditorFileSystem *efs = EditorInterface::get_singleton()->get_resource_filesystem();
	if (!efs) {
		return;
	}
	if (efs->is_scanning() || efs->is_importing()) {
		Callable retry = callable_mp(this, &MujocoEditorPlugin::_catch_up_imports);
		if (!efs->is_connected("filesystem_changed", retry)) {
			efs->connect("filesystem_changed", retry, CONNECT_ONE_SHOT | CONNECT_DEFERRED);
		}
		return;
	}
	// On disk: the editor's file tree leaves out files whose extension had no importer at its scan.
	bool xml = (bool)ProjectSettings::get_singleton()->get_setting("physics/mujoco/import_xml", true);
	PackedStringArray files;
	bool unknown = false;
	PackedStringArray dirs;
	dirs.push_back("res://");
	while (!dirs.is_empty()) {
		String dir = dirs[dirs.size() - 1];
		dirs.remove_at(dirs.size() - 1);
		Ref<DirAccess> da = DirAccess::open(dir);
		if (da.is_null() || FileAccess::file_exists(dir.path_join(".gdignore"))) {
			continue;
		}
		for (const String &sub : da->get_directories()) {
			if (!sub.begins_with(".")) {
				dirs.push_back(dir.path_join(sub));
			}
		}
		for (const String &f : da->get_files()) {
			String path = dir.path_join(f);
			String ext = f.get_extension().to_lower();
			if ((ext != "mjcf" && ext != "urdf" && !(xml && ext == "xml")) || FileAccess::file_exists(path + String(".import"))) {
				continue;
			}
			EditorFileSystemDirectory *fd = efs->get_filesystem_path(dir);
			if (fd && fd->find_file_index(f) >= 0) {
				files.push_back(path);
			} else {
				unknown = true;
			}
		}
	}
	if (unknown && !catch_up_scanned) {
		// Known to Godot after a rescan, which imports them as new files; then this runs again.
		catch_up_scanned = true;
		efs->connect("filesystem_changed", callable_mp(this, &MujocoEditorPlugin::_catch_up_imports), CONNECT_ONE_SHOT | CONNECT_DEFERRED);
		efs->scan();
		return;
	}
	if (!files.is_empty()) {
		UtilityFunctions::print(vformat("MuJoCo: importing %d model file(s) that were in the project before the addon's importers.", files.size()));
		efs->reimport_files(files);
	}
}

void MujocoEditorPlugin::_resources_reimported(const PackedStringArray &p_files) {
	apply_pending_import_skips();
}

void MujocoEditorPlugin::_selection_changed() {
	Vector<ObjectID> now;
	TypedArray<Node> nodes = EditorInterface::get_singleton()->get_selection()->get_selected_nodes();
	for (int i = 0; i < nodes.size(); i++) {
		if (MujocoModel3D *m = Object::cast_to<MujocoModel3D>(nodes[i])) {
			now.push_back(ObjectID(m->get_instance_id()));
		}
	}
	for (const Vector<ObjectID> *list : { &selected_models, &now }) {
		for (ObjectID id : *list) {
			if (MujocoModel3D *m = Object::cast_to<MujocoModel3D>(ObjectDB::get_instance(id))) {
				m->update_gizmos();
			}
		}
	}
	selected_models = now;
}

void MujocoEditorPlugin::_notification(int p_what) {
	if (p_what == NOTIFICATION_ENTER_TREE) {
		mjcf_importer.instantiate();
		urdf_importer.instantiate();
		add_import_plugin(mjcf_importer);
		add_import_plugin(urdf_importer);
		mjcf_scene_importer.instantiate();
		urdf_scene_importer.instantiate();
		add_import_plugin(mjcf_scene_importer);
		add_import_plugin(urdf_scene_importer);
		post_import.instantiate();
		add_scene_post_import_plugin(post_import);
		add_tool_menu_item("MuJoCo: Decompose Concave Collision Shapes", callable_mp(this, &MujocoEditorPlugin::_decompose_selection));
		inspector = Ref<MujocoInspectorPlugin>(memnew(MujocoInspectorPlugin));
		add_inspector_plugin(inspector);
		Ref<MujocoJointGizmoPlugin> gizmo = Ref<MujocoJointGizmoPlugin>(memnew(MujocoJointGizmoPlugin));
		gizmo->setup(this, Object::cast_to<MujocoInspectorPlugin>(inspector.ptr()));
		Object::cast_to<MujocoInspectorPlugin>(inspector.ptr())->set_gizmo(gizmo.ptr());
		joint_gizmo = gizmo;
		add_node_3d_gizmo_plugin(joint_gizmo);
		EditorInterface::get_singleton()->get_selection()->connect("selection_changed", callable_mp(this, &MujocoEditorPlugin::_selection_changed));
		EditorInterface::get_singleton()->get_resource_filesystem()->connect("resources_reimported", callable_mp(this, &MujocoEditorPlugin::_resources_reimported));
		callable_mp(this, &MujocoEditorPlugin::_attach_viewport_tools).call_deferred(); // after the editor UI is built
		callable_mp(this, &MujocoEditorPlugin::_catch_up_imports).call_deferred();
	} else if (p_what == NOTIFICATION_EXIT_TREE) {
		_detach_viewport_tools();
		EditorFileSystem *efs = EditorInterface::get_singleton()->get_resource_filesystem();
		if (efs && efs->is_connected("resources_reimported", callable_mp(this, &MujocoEditorPlugin::_resources_reimported))) {
			efs->disconnect("resources_reimported", callable_mp(this, &MujocoEditorPlugin::_resources_reimported));
		}
		EditorSelection *sel = EditorInterface::get_singleton()->get_selection();
		if (sel && sel->is_connected("selection_changed", callable_mp(this, &MujocoEditorPlugin::_selection_changed))) {
			sel->disconnect("selection_changed", callable_mp(this, &MujocoEditorPlugin::_selection_changed));
		}
		if (inspector.is_valid()) {
			Object::cast_to<MujocoInspectorPlugin>(inspector.ptr())->set_gizmo(nullptr);
		}
		remove_node_3d_gizmo_plugin(joint_gizmo);
		joint_gizmo.unref();
		remove_import_plugin(mjcf_importer);
		remove_import_plugin(urdf_importer);
		remove_import_plugin(mjcf_scene_importer);
		remove_import_plugin(urdf_scene_importer);
		mjcf_scene_importer.unref();
		urdf_scene_importer.unref();
		remove_scene_post_import_plugin(post_import);
		post_import.unref();
		remove_tool_menu_item("MuJoCo: Decompose Concave Collision Shapes");
		remove_inspector_plugin(inspector);
		inspector.unref();
		mjcf_importer.unref();
		urdf_importer.unref();
	}
}

} // namespace godot_mujoco
