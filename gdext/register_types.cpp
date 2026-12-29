// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <gdextension_interface.h>

#include <godot_cpp/classes/editor_plugin_registration.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

#include "regolith_atmosphere.hpp"
#include "regolith_body.hpp"
#include "regolith_talus.hpp"
#include "regolith_clouds.hpp"
#include "regolith_precipitation.hpp"
#include "regolith_editor.hpp"
#include "regolith_export.hpp"
#include "regolith_weather.hpp"
#include "regolith_collider.hpp"
#include "regolith_system.hpp"
#include "regolith_vessel.hpp"

using namespace godot;

namespace {

void initialize_regolith(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		GDREGISTER_INTERNAL_CLASS(RegolithExportPlugin);
		GDREGISTER_INTERNAL_CLASS(RegolithEditorPlugin);
		EditorPlugins::add_by_type<RegolithEditorPlugin>();
		return;
	}
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	GDREGISTER_CLASS(RegolithSystem);
	GDREGISTER_CLASS(RegolithBody);
	GDREGISTER_CLASS(RegolithCollider);
	GDREGISTER_CLASS(RegolithVessel);
	GDREGISTER_CLASS(RegolithAirEffect);
	GDREGISTER_CLASS(RegolithAtmosphere);
	GDREGISTER_CLASS(RegolithWeather);
	GDREGISTER_CLASS(RegolithCloudEffect);
	GDREGISTER_CLASS(RegolithClouds);
	GDREGISTER_CLASS(RegolithTalusEffect);
	GDREGISTER_CLASS(RegolithTalusShadowEffect);
	GDREGISTER_CLASS(RegolithTalusFinishEffect);
	GDREGISTER_CLASS(RegolithTalusVoxelEffect);
	GDREGISTER_CLASS(RegolithTalus);
	GDREGISTER_CLASS(RegolithPrecipitation);
}

void uninitialize_regolith(ModuleInitializationLevel p_level) {
}

} // namespace

extern "C" {

GDExtensionBool GDE_EXPORT regolith_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_regolith);
	init_obj.register_terminator(uninitialize_regolith);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}

}
