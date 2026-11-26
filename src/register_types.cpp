#include "mj_util.h"
#include "mujoco_attachment_3d.h"
#include "mujoco_controller.h"
#include "mujoco_decomposition.h"
#include "mujoco_handles.h"
#include "mujoco_model.h"
#include "mujoco_model_3d.h"
#include "mujoco_spec.h"
#include "mujoco_world.h"
#include "mujoco_perturber.h"
#include "mujoco_weld_3d.h"
#include "mujoco_world_state.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cstring>

using namespace godot;

namespace godot_mujoco {

static void mj_warning_handler(const char *msg) {
	// Attach conflicts (e.g. a model <option> replaced by the world settings) are expected and
	// reported by the world itself (SPEC §5.5).
	if (strstr(msg, "Attach conflict")) {
		UtilityFunctions::print_verbose("MuJoCo: ", String::utf8(msg));
		return;
	}
	UtilityFunctions::push_warning("MuJoCo: ", String::utf8(msg));
}

static void mj_error_handler(const char *msg) {
	UtilityFunctions::push_error("MuJoCo error: ", String::utf8(msg));
}

void install_mujoco_log_handlers() {
	mju_user_warning = mj_warning_handler;
	mju_user_error = mj_error_handler;
}

void register_editor_types();
void unregister_editor_types();

} // namespace godot_mujoco

using namespace godot_mujoco;

static void initialize_godot_mujoco(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
		if (mj_version() != mjVERSION_HEADER) {
			UtilityFunctions::push_error(vformat("godot-mujoco was built for MuJoCo %d but loaded libmujoco %s; rebuild the extension.", mjVERSION_HEADER, mj_versionString()));
		}
		install_mujoco_log_handlers();
		GDREGISTER_INTERNAL_CLASS(MujocoServer);
		GDREGISTER_CLASS(MujocoModel);
		register_spec_classes();
		GDREGISTER_CLASS(MujocoModel3D);
		GDREGISTER_CLASS(MujocoAttachment3D);
		GDREGISTER_CLASS(MujocoWeld3D);
		GDREGISTER_CLASS(MujocoWorld);
		GDREGISTER_CLASS(MujocoController);
		GDREGISTER_CLASS(MujocoPerturber);
		GDREGISTER_CLASS(MujocoConvexDecomposition);
		GDREGISTER_ABSTRACT_CLASS(MujocoHandle);
		GDREGISTER_ABSTRACT_CLASS(MujocoBody);
		GDREGISTER_ABSTRACT_CLASS(MujocoJoint);
		GDREGISTER_ABSTRACT_CLASS(MujocoActuator);
		GDREGISTER_ABSTRACT_CLASS(MujocoSite);
		GDREGISTER_ABSTRACT_CLASS(MujocoSensor);
		GDREGISTER_ABSTRACT_CLASS(MujocoGeom);
		GDREGISTER_ABSTRACT_CLASS(MujocoEquality);
		GDREGISTER_ABSTRACT_CLASS(MujocoTendon);
		WorldSettings::register_project_settings();
		MujocoServer::create_singleton();
	} else if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		register_editor_types();
	}
}

static void uninitialize_godot_mujoco(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
		MujocoServer::free_singleton();
	} else if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		unregister_editor_types();
	}
}

extern "C" {
GDExtensionBool GDE_EXPORT godot_mujoco_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address,
		const GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_godot_mujoco);
	init_obj.register_terminator(uninitialize_godot_mujoco);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}
}
