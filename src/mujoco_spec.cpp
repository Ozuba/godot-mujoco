#include "mujoco_spec.h"

#include "mjs_fields.gen.h"
#include "mj_util.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot_mujoco {

// ---------------------------------------------------------------------------------------------
// Field tables

const GMField *gm_fields_for(mjtObj p_type, int &r_count) {
#define GM_CASE(m_obj, m_struct)               \
	case m_obj:                                \
		r_count = GM_NFIELDS_##m_struct;       \
		return GM_FIELDS_##m_struct;
	switch (p_type) {
		GM_CASE(mjOBJ_BODY, mjsBody)
		GM_CASE(mjOBJ_FRAME, mjsFrame)
		GM_CASE(mjOBJ_JOINT, mjsJoint)
		GM_CASE(mjOBJ_GEOM, mjsGeom)
		GM_CASE(mjOBJ_SITE, mjsSite)
		GM_CASE(mjOBJ_CAMERA, mjsCamera)
		GM_CASE(mjOBJ_LIGHT, mjsLight)
		GM_CASE(mjOBJ_FLEX, mjsFlex)
		GM_CASE(mjOBJ_MESH, mjsMesh)
		GM_CASE(mjOBJ_HFIELD, mjsHField)
		GM_CASE(mjOBJ_SKIN, mjsSkin)
		GM_CASE(mjOBJ_TEXTURE, mjsTexture)
		GM_CASE(mjOBJ_MATERIAL, mjsMaterial)
		GM_CASE(mjOBJ_PAIR, mjsPair)
		GM_CASE(mjOBJ_EXCLUDE, mjsExclude)
		GM_CASE(mjOBJ_EQUALITY, mjsEquality)
		GM_CASE(mjOBJ_TENDON, mjsTendon)
		GM_CASE(mjOBJ_ACTUATOR, mjsActuator)
		GM_CASE(mjOBJ_SENSOR, mjsSensor)
		GM_CASE(mjOBJ_NUMERIC, mjsNumeric)
		GM_CASE(mjOBJ_TEXT, mjsText)
		GM_CASE(mjOBJ_TUPLE, mjsTuple)
		GM_CASE(mjOBJ_KEY, mjsKey)
		default:
			r_count = 0;
			return nullptr;
	}
#undef GM_CASE
}

const GMField *gm_find_field(mjtObj p_type, const String &p_name) {
	int n = 0;
	const GMField *f = gm_fields_for(p_type, n);
	CharString cs = p_name.utf8();
	for (int i = 0; i < n; i++) {
		if (strcmp(f[i].name, cs.get_data()) == 0) {
			return &f[i];
		}
	}
	return nullptr;
}

void *gm_struct_of(mjsElement *e) {
	switch (e->elemtype) {
		case mjOBJ_BODY:
			return mjs_asBody(e);
		case mjOBJ_FRAME:
			return mjs_asFrame(e);
		case mjOBJ_JOINT:
			return mjs_asJoint(e);
		case mjOBJ_GEOM:
			return mjs_asGeom(e);
		case mjOBJ_SITE:
			return mjs_asSite(e);
		case mjOBJ_CAMERA:
			return mjs_asCamera(e);
		case mjOBJ_LIGHT:
			return mjs_asLight(e);
		case mjOBJ_FLEX:
			return mjs_asFlex(e);
		case mjOBJ_MESH:
			return mjs_asMesh(e);
		case mjOBJ_HFIELD:
			return mjs_asHField(e);
		case mjOBJ_SKIN:
			return mjs_asSkin(e);
		case mjOBJ_TEXTURE:
			return mjs_asTexture(e);
		case mjOBJ_MATERIAL:
			return mjs_asMaterial(e);
		case mjOBJ_PAIR:
			return mjs_asPair(e);
		case mjOBJ_EXCLUDE:
			return mjs_asExclude(e);
		case mjOBJ_EQUALITY:
			return mjs_asEquality(e);
		case mjOBJ_TENDON:
			return mjs_asTendon(e);
		case mjOBJ_ACTUATOR:
			return mjs_asActuator(e);
		case mjOBJ_SENSOR:
			return mjs_asSensor(e);
		case mjOBJ_NUMERIC:
			return mjs_asNumeric(e);
		case mjOBJ_TEXT:
			return mjs_asText(e);
		case mjOBJ_TUPLE:
			return mjs_asTuple(e);
		case mjOBJ_KEY:
			return mjs_asKey(e);
		default:
			return nullptr;
	}
}

static bool is_quat_field(const GMField &f) {
	return f.count == 4 && String(f.name).ends_with("quat");
}

Variant gm_field_get(const void *p_struct, const GMField &f) {
	const char *base = (const char *)p_struct + f.offset;
	switch (f.kind) {
		case GM_DOUBLE: {
			const double *v = (const double *)base;
			if (f.count == 1) {
				return v[0];
			}
			if (is_quat_field(f)) {
				return quat_from_mj(v);
			}
			if (f.count == 2) {
				return Vector2(v[0], v[1]);
			}
			if (f.count == 3) {
				return Vector3(v[0], v[1], v[2]);
			}
			PackedFloat64Array a;
			a.resize(f.count);
			for (int i = 0; i < f.count; i++) {
				a.set(i, v[i]);
			}
			return a;
		}
		case GM_FLOAT: {
			const float *v = (const float *)base;
			if (f.count == 1) {
				return v[0];
			}
			if (f.count == 4 && String(f.name) == "rgba") {
				return Color(v[0], v[1], v[2], v[3]);
			}
			if (f.count == 3) {
				return Vector3(v[0], v[1], v[2]);
			}
			PackedFloat32Array a;
			a.resize(f.count);
			for (int i = 0; i < f.count; i++) {
				a.set(i, v[i]);
			}
			return a;
		}
		case GM_INT:
		case GM_ENUM: {
			const int *v = (const int *)base;
			if (f.count == 1) {
				return v[0];
			}
			PackedInt32Array a;
			a.resize(f.count);
			for (int i = 0; i < f.count; i++) {
				a.set(i, v[i]);
			}
			return a;
		}
		case GM_BYTE: {
			const unsigned char *v = (const unsigned char *)base;
			if (f.count == 1) {
				return (int)v[0];
			}
			PackedByteArray a;
			a.resize(f.count);
			for (int i = 0; i < f.count; i++) {
				a.set(i, v[i]);
			}
			return a;
		}
		case GM_SIZE:
			return (int64_t)(*(const mjtSize *)base);
		case GM_CHARS:
			return String::utf8(base, f.count).get_slice(String::chr(0), 0);
		case GM_STRING: {
			const char *s = mjs_getString(*(mjString *const *)base);
			return s ? String::utf8(s) : String();
		}
		case GM_STRINGVEC: {
			PackedStringArray a;
			const mjStringVec *v = *(mjStringVec *const *)base;
			for (int i = 0; const char *s = mjs_getInStringVec(v, i); i++) {
				a.push_back(String::utf8(s));
			}
			return a;
		}
		case GM_DOUBLEVEC: {
			int n = 0;
			const double *d = mjs_getDouble(*(mjDoubleVec *const *)base, &n);
			PackedFloat64Array a;
			a.resize(n);
			for (int i = 0; i < n; i++) {
				a.set(i, d[i]);
			}
			return a;
		}
		default:
			// Float and int vectors have no C getter; they're write-only (DECISIONS.md D22).
			return Variant();
	}
}

// Numbers from any numeric Variant (scalar, vectors, quaternion, color, packed arrays, Array).
bool gm_variant_to_doubles(const Variant &v, std::vector<double> &out, bool p_quat) {
	out.clear();
	switch (v.get_type()) {
		case Variant::FLOAT:
		case Variant::INT:
		case Variant::BOOL:
			out.push_back((double)v);
			return true;
		case Variant::VECTOR2: {
			Vector2 x = v;
			out = { x.x, x.y };
			return true;
		}
		case Variant::VECTOR3: {
			Vector3 x = v;
			out = { x.x, x.y, x.z };
			return true;
		}
		case Variant::VECTOR4: {
			Vector4 x = v;
			out = { x.x, x.y, x.z, x.w };
			return true;
		}
		case Variant::QUATERNION: {
			Quaternion q = v;
			if (p_quat) {
				out = { q.w, q.x, q.y, q.z };
			} else {
				out = { q.x, q.y, q.z, q.w };
			}
			return true;
		}
		case Variant::COLOR: {
			Color c = v;
			out = { c.r, c.g, c.b, c.a };
			return true;
		}
		case Variant::PACKED_FLOAT64_ARRAY: {
			PackedFloat64Array a = v;
			out.assign(a.ptr(), a.ptr() + a.size());
			return true;
		}
		case Variant::PACKED_FLOAT32_ARRAY: {
			PackedFloat32Array a = v;
			out.assign(a.ptr(), a.ptr() + a.size());
			return true;
		}
		case Variant::PACKED_INT32_ARRAY: {
			PackedInt32Array a = v;
			out.assign(a.ptr(), a.ptr() + a.size());
			return true;
		}
		case Variant::ARRAY: {
			Array a = v;
			for (int i = 0; i < a.size(); i++) {
				out.push_back((double)a[i]);
			}
			return true;
		}
		default:
			return false;
	}
}

bool gm_field_set(void *p_struct, const GMField &f, const Variant &p_value, String &r_error) {
	char *base = (char *)p_struct + f.offset;
	std::vector<double> nums;
	switch (f.kind) {
		case GM_DOUBLE:
		case GM_FLOAT:
		case GM_INT:
		case GM_ENUM:
		case GM_BYTE:
		case GM_SIZE: {
			if (!gm_variant_to_doubles(p_value, nums, is_quat_field(f))) {
				r_error = vformat("'%s' expects numbers, got %s.", f.name, Variant::get_type_name(p_value.get_type()));
				return false;
			}
			// A single number sets the first coefficient (e.g. joint damping, whose higher
			// polynomial coefficients stay); otherwise the count must match.
			if (nums.size() != 1 && (int)nums.size() != f.count) {
				r_error = vformat("'%s' expects %d values, got %d.", f.name, f.count, (int64_t)nums.size());
				return false;
			}
			for (size_t i = 0; i < nums.size(); i++) {
				switch (f.kind) {
					case GM_DOUBLE:
						((double *)base)[i] = nums[i];
						break;
					case GM_FLOAT:
						((float *)base)[i] = (float)nums[i];
						break;
					case GM_INT:
					case GM_ENUM:
						((int *)base)[i] = (int)nums[i];
						break;
					case GM_BYTE:
						((unsigned char *)base)[i] = (unsigned char)nums[i];
						break;
					case GM_SIZE:
						*(mjtSize *)base = (mjtSize)nums[i];
						break;
					default:
						break;
				}
			}
			return true;
		}
		case GM_CHARS: {
			CharString cs = String(p_value).utf8();
			memset(base, 0, f.count);
			memcpy(base, cs.get_data(), MIN((int)cs.length(), f.count));
			return true;
		}
		case GM_STRING:
			mjs_setString(*(mjString **)base, String(p_value).utf8().get_data());
			return true;
		case GM_STRINGVEC: {
			mjStringVec *v = *(mjStringVec **)base;
			mjs_setStringVec(v, "");
			PackedStringArray a = p_value;
			for (const String &s : a) {
				mjs_appendString(v, s.utf8().get_data());
			}
			return true;
		}
		case GM_DOUBLEVEC:
			if (!gm_variant_to_doubles(p_value, nums, false)) {
				r_error = vformat("'%s' expects numbers.", f.name);
				return false;
			}
			mjs_setDouble(*(mjDoubleVec **)base, nums.data(), (int)nums.size());
			return true;
		case GM_FLOATVEC: {
			if (!gm_variant_to_doubles(p_value, nums, false)) {
				r_error = vformat("'%s' expects numbers.", f.name);
				return false;
			}
			std::vector<float> fl(nums.begin(), nums.end());
			mjs_setFloat(*(mjFloatVec **)base, fl.data(), (int)fl.size());
			return true;
		}
		case GM_INTVEC: {
			if (!gm_variant_to_doubles(p_value, nums, false)) {
				r_error = vformat("'%s' expects numbers.", f.name);
				return false;
			}
			std::vector<int> iv(nums.begin(), nums.end());
			mjs_setInt(*(mjIntVec **)base, iv.data(), (int)iv.size());
			return true;
		}
	}
	return false;
}

PropertyInfo gm_field_property(const GMField &f) {
	Variant::Type t = Variant::NIL;
	switch (f.kind) {
		case GM_DOUBLE:
			t = f.count == 1 ? Variant::FLOAT : is_quat_field(f) ? Variant::QUATERNION
					: f.count == 2                                 ? Variant::VECTOR2
					: f.count == 3                                 ? Variant::VECTOR3
																   : Variant::PACKED_FLOAT64_ARRAY;
			break;
		case GM_FLOAT:
			t = f.count == 1 ? Variant::FLOAT : (f.count == 4 && String(f.name) == "rgba") ? Variant::COLOR
					: f.count == 3                                                         ? Variant::VECTOR3
																						   : Variant::PACKED_FLOAT32_ARRAY;
			break;
		case GM_INT:
		case GM_ENUM:
			t = f.count == 1 ? Variant::INT : Variant::PACKED_INT32_ARRAY;
			break;
		case GM_BYTE:
			t = f.count == 1 ? Variant::INT : Variant::PACKED_BYTE_ARRAY;
			break;
		case GM_SIZE:
			t = Variant::INT;
			break;
		case GM_CHARS:
		case GM_STRING:
			t = Variant::STRING;
			break;
		case GM_STRINGVEC:
			t = Variant::PACKED_STRING_ARRAY;
			break;
		case GM_DOUBLEVEC:
			t = Variant::PACKED_FLOAT64_ARRAY;
			break;
		default:
			break;
	}
	return PropertyInfo(t, f.name, PROPERTY_HINT_NONE, f.type_name, PROPERTY_USAGE_EDITOR);
}

// ---------------------------------------------------------------------------------------------
// MujocoSpecElement

Ref<MujocoSpecElement> MujocoSpecElement::wrap(const Ref<MujocoModel> &p_model, mjsElement *e) {
	Ref<MujocoSpecElement> r;
	if (!e) {
		return r;
	}
	switch (e->elemtype) {
		case mjOBJ_BODY:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecBody));
			break;
		case mjOBJ_FRAME:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecFrame));
			break;
		case mjOBJ_JOINT:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecJoint));
			break;
		case mjOBJ_GEOM:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecGeom));
			break;
		case mjOBJ_SITE:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecSite));
			break;
		case mjOBJ_CAMERA:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecCamera));
			break;
		case mjOBJ_LIGHT:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecLight));
			break;
		case mjOBJ_ACTUATOR:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecActuator));
			break;
		case mjOBJ_SENSOR:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecSensor));
			break;
		case mjOBJ_EQUALITY:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecEquality));
			break;
		case mjOBJ_TENDON:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecTendon));
			break;
		case mjOBJ_KEY:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecKeyframe));
			break;
		case mjOBJ_MESH:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecMesh));
			break;
		case mjOBJ_MATERIAL:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecMaterial));
			break;
		case mjOBJ_TEXTURE:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecTexture));
			break;
		case mjOBJ_EXCLUDE:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecExclude));
			break;
		case mjOBJ_PAIR:
			r = Ref<MujocoSpecElement>(memnew(MujocoSpecPair));
			break;
		default:
			r.instantiate();
			break;
	}
	r->_setup(p_model, e);
	return r;
}

void MujocoSpecElement::_setup(const Ref<MujocoModel> &p_model, mjsElement *p_element) {
	model = p_model;
	element = p_element;
	spec_serial = p_model.is_valid() ? p_model->get_spec_serial() : 0;
}

bool MujocoSpecElement::is_valid() const {
	return element && model.is_valid() && model->get_spec_serial() == spec_serial;
}

String MujocoSpecElement::get_kind() const {
	ERR_FAIL_COND_V_MSG(!is_valid(), String(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	return String(mju_type2Str(element->elemtype));
}

String MujocoSpecElement::get_name() const {
	ERR_FAIL_COND_V_MSG(!is_valid(), String(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	return spec_name(element);
}

void MujocoSpecElement::set_name(const String &p_name) {
	ERR_FAIL_COND_MSG(!is_valid(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	ERR_FAIL_COND_MSG(mjs_setName(element, p_name.utf8().get_data()) != 0, "MujocoSpecElement: could not rename to " + p_name);
	model->_spec_edited();
}

void MujocoSpecElement::remove() {
	ERR_FAIL_COND_MSG(!is_valid(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	ERR_FAIL_COND_MSG(mjs_delete(model->get_spec(), element) != 0, "MujocoSpecElement.remove: " + String::utf8(mjs_getError(model->get_spec())));
	element = nullptr;
	model->_spec_edited();
}

Variant MujocoSpecElement::get_field(const String &p_name) const {
	ERR_FAIL_COND_V_MSG(!is_valid(), Variant(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	const GMField *f = gm_find_field(element->elemtype, p_name);
	ERR_FAIL_NULL_V_MSG(f, Variant(), vformat("%s has no field '%s'.", mju_type2Str(element->elemtype), p_name));
	return gm_field_get(gm_struct_of(element), *f);
}

void MujocoSpecElement::set_field(const String &p_name, const Variant &p_value) {
	ERR_FAIL_COND_MSG(!is_valid(), "MujocoSpecElement: the element no longer exists (its model was reloaded).");
	const GMField *f = gm_find_field(element->elemtype, p_name);
	ERR_FAIL_NULL_MSG(f, vformat("%s has no field '%s'.", mju_type2Str(element->elemtype), p_name));
	String err;
	ERR_FAIL_COND_MSG(!gm_field_set(gm_struct_of(element), *f, p_value, err), err);
	model->_spec_edited();
}

PackedStringArray MujocoSpecElement::get_field_names() const {
	PackedStringArray out;
	if (!is_valid()) {
		return out;
	}
	int n = 0;
	const GMField *f = gm_fields_for(element->elemtype, n);
	for (int i = 0; i < n; i++) {
		out.push_back(f[i].name);
	}
	return out;
}

bool MujocoSpecElement::_get(const StringName &p_name, Variant &r_ret) const {
	if (!is_valid()) {
		return false;
	}
	const GMField *f = gm_find_field(element->elemtype, p_name);
	if (!f || f->kind == GM_FLOATVEC || f->kind == GM_INTVEC) {
		return false;
	}
	r_ret = gm_field_get(gm_struct_of(element), *f);
	return true;
}

bool MujocoSpecElement::_set(const StringName &p_name, const Variant &p_value) {
	if (!is_valid()) {
		return false;
	}
	const GMField *f = gm_find_field(element->elemtype, p_name);
	if (!f) {
		return false;
	}
	String err;
	if (!gm_field_set(gm_struct_of(element), *f, p_value, err)) {
		ERR_PRINT(err);
		return true;
	}
	model->_spec_edited();
	return true;
}

void MujocoSpecElement::_get_property_list(List<PropertyInfo> *p_list) const {
	if (!is_valid()) {
		return;
	}
	int n = 0;
	const GMField *f = gm_fields_for(element->elemtype, n);
	for (int i = 0; i < n; i++) {
		if (f[i].kind != GM_FLOATVEC && f[i].kind != GM_INTVEC) {
			p_list->push_back(gm_field_property(f[i]));
		}
	}
}

void MujocoSpecElement::_bind_methods() {
	ClassDB::bind_method(D_METHOD("is_valid"), &MujocoSpecElement::is_valid);
	ClassDB::bind_method(D_METHOD("get_kind"), &MujocoSpecElement::get_kind);
	ClassDB::bind_method(D_METHOD("get_name"), &MujocoSpecElement::get_name);
	ClassDB::bind_method(D_METHOD("set_name", "name"), &MujocoSpecElement::set_name);
	ClassDB::bind_method(D_METHOD("remove"), &MujocoSpecElement::remove);
	ClassDB::bind_method(D_METHOD("get_field", "name"), &MujocoSpecElement::get_field);
	ClassDB::bind_method(D_METHOD("set_field", "name", "value"), &MujocoSpecElement::set_field);
	ClassDB::bind_method(D_METHOD("get_field_names"), &MujocoSpecElement::get_field_names);
	ClassDB::bind_method(D_METHOD("get_model"), &MujocoSpecElement::get_model);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "name", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_EDITOR), "set_name", "get_name");
}

// ---------------------------------------------------------------------------------------------
// MujocoSpecBody

mjsBody *MujocoSpecBody::_body() const {
	ERR_FAIL_COND_V_MSG(!is_valid(), nullptr, "MujocoSpecBody: the body no longer exists (its model was reloaded).");
	return mjs_asBody(element);
}

static void name_new(const Ref<MujocoModel> &m, mjsElement *e, const String &p_name) {
	if (e && !p_name.is_empty() && mjs_setName(e, p_name.utf8().get_data()) != 0) {
		ERR_PRINT("MuJoCo spec: could not name the new element '" + p_name + "'.");
	}
	m->_spec_edited();
}

#define GM_ADD_CHILD(m_method, m_expr)                                       \
	Ref<MujocoSpecElement> MujocoSpecBody::m_method(const String &p_name) {  \
		mjsBody *b = _body();                                                \
		ERR_FAIL_NULL_V(b, Ref<MujocoSpecElement>());                        \
		mjsElement *e = (m_expr)->element;                                   \
		name_new(model, e, p_name);                                          \
		return wrap(model, e);                                               \
	}

Ref<MujocoSpecBody> MujocoSpecBody::add_body(const String &p_name) {
	mjsBody *b = _body();
	ERR_FAIL_NULL_V(b, Ref<MujocoSpecBody>());
	mjsElement *e = mjs_addBody(b, nullptr)->element;
	name_new(model, e, p_name);
	return wrap(model, e);
}
GM_ADD_CHILD(add_joint, mjs_addJoint(b, nullptr))
GM_ADD_CHILD(add_free_joint, mjs_addFreeJoint(b))
GM_ADD_CHILD(add_geom, mjs_addGeom(b, nullptr))
GM_ADD_CHILD(add_site, mjs_addSite(b, nullptr))
GM_ADD_CHILD(add_camera, mjs_addCamera(b, nullptr))
GM_ADD_CHILD(add_light, mjs_addLight(b, nullptr))
GM_ADD_CHILD(add_frame, mjs_addFrame(b, nullptr))

template <typename T>
TypedArray<MujocoSpecElement> MujocoSpecBody::_children(mjtObj p_type) const {
	TypedArray<MujocoSpecElement> out;
	mjsBody *b = _body();
	if (!b) {
		return out;
	}
	for (mjsElement *e = mjs_firstChild(b, p_type, 0); e; e = mjs_nextChild(b, e, 0)) {
		out.push_back(wrap(model, e));
	}
	return out;
}

TypedArray<MujocoSpecElement> MujocoSpecBody::get_bodies() const { return _children<mjsBody>(mjOBJ_BODY); }
TypedArray<MujocoSpecElement> MujocoSpecBody::get_joints() const { return _children<mjsJoint>(mjOBJ_JOINT); }
TypedArray<MujocoSpecElement> MujocoSpecBody::get_geoms() const { return _children<mjsGeom>(mjOBJ_GEOM); }
TypedArray<MujocoSpecElement> MujocoSpecBody::get_sites() const { return _children<mjsSite>(mjOBJ_SITE); }

Ref<MujocoSpecBody> MujocoSpecBody::get_parent() const {
	mjsBody *b = _body();
	ERR_FAIL_NULL_V(b, Ref<MujocoSpecBody>());
	mjsBody *p = mjs_getParent(element);
	if (!p || p == b) {
		return Ref<MujocoSpecBody>();
	}
	return wrap(model, p->element);
}

void MujocoSpecBody::_bind_methods() {
	ClassDB::bind_method(D_METHOD("add_body", "name"), &MujocoSpecBody::add_body, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_joint", "name"), &MujocoSpecBody::add_joint, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_free_joint", "name"), &MujocoSpecBody::add_free_joint, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_geom", "name"), &MujocoSpecBody::add_geom, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_site", "name"), &MujocoSpecBody::add_site, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_camera", "name"), &MujocoSpecBody::add_camera, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_light", "name"), &MujocoSpecBody::add_light, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("add_frame", "name"), &MujocoSpecBody::add_frame, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("get_bodies"), &MujocoSpecBody::get_bodies);
	ClassDB::bind_method(D_METHOD("get_joints"), &MujocoSpecBody::get_joints);
	ClassDB::bind_method(D_METHOD("get_geoms"), &MujocoSpecBody::get_geoms);
	ClassDB::bind_method(D_METHOD("get_sites"), &MujocoSpecBody::get_sites);
	ClassDB::bind_method(D_METHOD("get_parent"), &MujocoSpecBody::get_parent);
}

// ---------------------------------------------------------------------------------------------
// MujocoSpecActuator

#define GM_ACT_OR_FAIL()                                                          \
	ERR_FAIL_COND_MSG(!is_valid(), "MujocoSpecActuator: the actuator no longer exists."); \
	mjsActuator *a = mjs_asActuator(element);

static void check_result(const char *err) {
	if (err && err[0]) {
		ERR_PRINT(String("MujocoSpecActuator: ") + String::utf8(err));
	}
}

void MujocoSpecActuator::set_to_motor() {
	GM_ACT_OR_FAIL();
	check_result(mjs_setToMotor(a));
	model->_spec_edited();
}

void MujocoSpecActuator::set_to_position(double p_kp, double p_kv) {
	GM_ACT_OR_FAIL();
	double kv[1] = { p_kv };
	check_result(mjs_setToPosition(a, p_kp, kv, nullptr, nullptr, 0));
	model->_spec_edited();
}

void MujocoSpecActuator::set_to_velocity(double p_kv) {
	GM_ACT_OR_FAIL();
	check_result(mjs_setToVelocity(a, p_kv));
	model->_spec_edited();
}

void MujocoSpecActuator::set_to_damper(double p_kv) {
	GM_ACT_OR_FAIL();
	check_result(mjs_setToDamper(a, p_kv));
	model->_spec_edited();
}

void MujocoSpecActuator::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_to_motor"), &MujocoSpecActuator::set_to_motor);
	ClassDB::bind_method(D_METHOD("set_to_position", "kp", "kv"), &MujocoSpecActuator::set_to_position, DEFVAL(0.0));
	ClassDB::bind_method(D_METHOD("set_to_velocity", "kv"), &MujocoSpecActuator::set_to_velocity);
	ClassDB::bind_method(D_METHOD("set_to_damper", "kv"), &MujocoSpecActuator::set_to_damper);
}

void register_spec_classes() {
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecElement);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecBody);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecActuator);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecFrame);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecJoint);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecGeom);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecSite);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecCamera);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecLight);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecSensor);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecEquality);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecTendon);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecKeyframe);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecMesh);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecMaterial);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecTexture);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecExclude);
	GDREGISTER_ABSTRACT_CLASS(MujocoSpecPair);
}

} // namespace godot_mujoco
