#include "secondary_motion.h"
#include "sm_resources.h"
#include "sm_wind.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;

static void initialize_secondary_motion(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	GDREGISTER_CLASS(SMProfile);
	GDREGISTER_CLASS(SMGroup);
	GDREGISTER_CLASS(SMCollider);
	GDREGISTER_CLASS(SMPreset);
	GDREGISTER_CLASS(SMWind);
	GDREGISTER_CLASS(SecondaryMotion);
}

static void uninitialize_secondary_motion(ModuleInitializationLevel p_level) {
	(void)p_level;
}

extern "C" {
GDExtensionBool GDE_EXPORT secondary_motion_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_secondary_motion);
	init_obj.register_terminator(uninitialize_secondary_motion);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}
}
