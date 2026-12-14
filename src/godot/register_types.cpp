#include "afterflow.h"
#include "afterflow_server.h"
#include "af_resources.h"
#include "af_wind.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;

static void initialize_afterflow(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	GDREGISTER_CLASS(AFProfile);
	GDREGISTER_CLASS(AFGroup);
	GDREGISTER_CLASS(AFCollider);
	GDREGISTER_CLASS(AFPreset);
	GDREGISTER_CLASS(AFWind);
	GDREGISTER_CLASS(Afterflow);
	GDREGISTER_CLASS(AfterflowServer);
	AfterflowServer::create_singleton();
}

static void uninitialize_afterflow(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	AfterflowServer::free_singleton();
}

extern "C" {
GDExtensionBool GDE_EXPORT afterflow_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_afterflow);
	init_obj.register_terminator(uninitialize_afterflow);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}
}
