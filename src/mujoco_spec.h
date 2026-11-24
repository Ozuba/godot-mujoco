// Building and editing models in code (SPEC §5.6): wrappers around mjSpec elements whose
// properties are generated from mjspec.h (tools/gen_spec_fields.py).
#pragma once

#include "mujoco_model.h"

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <vector>

namespace godot_mujoco {

using namespace godot;

struct GMField;

// Field table of the struct behind an element type, or null.
const GMField *gm_fields_for(mjtObj p_type, int &r_count);
const GMField *gm_find_field(mjtObj p_type, const String &p_name);
// Pointer to the mjs* struct of an element (its first member is the element pointer).
void *gm_struct_of(mjsElement *p_element);
Variant gm_field_get(const void *p_struct, const GMField &p_field);
bool gm_field_set(void *p_struct, const GMField &p_field, const Variant &p_value, String &r_error);
PropertyInfo gm_field_property(const GMField &p_field);
// Numbers from any numeric Variant; quaternions in MuJoCo order (w, x, y, z) if p_quat.
bool gm_variant_to_doubles(const Variant &p_value, std::vector<double> &r_out, bool p_quat);

class MujocoSpecElement : public RefCounted {
	GDCLASS(MujocoSpecElement, RefCounted)

protected:
	Ref<MujocoModel> model;
	mjsElement *element = nullptr;
	uint64_t spec_serial = 0;

	static void _bind_methods();
	bool _get(const StringName &p_name, Variant &r_ret) const;
	bool _set(const StringName &p_name, const Variant &p_value);
	void _get_property_list(List<PropertyInfo> *p_list) const;

public:
	static Ref<MujocoSpecElement> wrap(const Ref<MujocoModel> &p_model, mjsElement *p_element);
	void _setup(const Ref<MujocoModel> &p_model, mjsElement *p_element);

	bool is_valid() const;
	mjsElement *get_element() const { return is_valid() ? element : nullptr; }
	Ref<MujocoModel> get_model() const { return model; }
	String get_kind() const;
	String get_name() const;
	void set_name(const String &p_name);
	void remove();
	Variant get_field(const String &p_name) const;
	void set_field(const String &p_name, const Variant &p_value);
	PackedStringArray get_field_names() const;
};

class MujocoSpecBody : public MujocoSpecElement {
	GDCLASS(MujocoSpecBody, MujocoSpecElement)

	mjsBody *_body() const;
	template <typename T>
	TypedArray<MujocoSpecElement> _children(mjtObj p_type) const;

protected:
	static void _bind_methods();

public:
	Ref<MujocoSpecBody> add_body(const String &p_name = String());
	Ref<MujocoSpecElement> add_joint(const String &p_name = String());
	Ref<MujocoSpecElement> add_free_joint(const String &p_name = String());
	Ref<MujocoSpecElement> add_geom(const String &p_name = String());
	Ref<MujocoSpecElement> add_site(const String &p_name = String());
	Ref<MujocoSpecElement> add_camera(const String &p_name = String());
	Ref<MujocoSpecElement> add_light(const String &p_name = String());
	Ref<MujocoSpecElement> add_frame(const String &p_name = String());
	TypedArray<MujocoSpecElement> get_bodies() const;
	TypedArray<MujocoSpecElement> get_joints() const;
	TypedArray<MujocoSpecElement> get_geoms() const;
	TypedArray<MujocoSpecElement> get_sites() const;
	Ref<MujocoSpecBody> get_parent() const;
};

class MujocoSpecActuator : public MujocoSpecElement {
	GDCLASS(MujocoSpecActuator, MujocoSpecElement)

protected:
	static void _bind_methods();

public:
	void set_to_motor();
	void set_to_position(double p_kp, double p_kv = 0.0);
	void set_to_velocity(double p_kv);
	void set_to_damper(double p_kv);
};

#define GM_SIMPLE_ELEMENT(m_class)                \
	class m_class : public MujocoSpecElement {    \
		GDCLASS(m_class, MujocoSpecElement)       \
                                                  \
	protected:                                    \
		static void _bind_methods() {}            \
	};

GM_SIMPLE_ELEMENT(MujocoSpecFrame)
GM_SIMPLE_ELEMENT(MujocoSpecJoint)
GM_SIMPLE_ELEMENT(MujocoSpecGeom)
GM_SIMPLE_ELEMENT(MujocoSpecSite)
GM_SIMPLE_ELEMENT(MujocoSpecCamera)
GM_SIMPLE_ELEMENT(MujocoSpecLight)
GM_SIMPLE_ELEMENT(MujocoSpecSensor)
GM_SIMPLE_ELEMENT(MujocoSpecEquality)
GM_SIMPLE_ELEMENT(MujocoSpecTendon)
GM_SIMPLE_ELEMENT(MujocoSpecKeyframe)
GM_SIMPLE_ELEMENT(MujocoSpecMesh)
GM_SIMPLE_ELEMENT(MujocoSpecMaterial)
GM_SIMPLE_ELEMENT(MujocoSpecTexture)
GM_SIMPLE_ELEMENT(MujocoSpecExclude)
GM_SIMPLE_ELEMENT(MujocoSpecPair)

void register_spec_classes();

} // namespace godot_mujoco
