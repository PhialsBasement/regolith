// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith_export.hpp"

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/file_access.hpp>

using namespace godot;

namespace {

const char *const ADDON_DIR = "res://addons/regolith/";
const char *const SOURCE_PREFIX = "regolith_talus_";

bool is_talus_source(const String &p_file) {
	const String extension = p_file.get_extension();
	return p_file.begins_with(SOURCE_PREFIX) && (extension == "glsl" || extension == "glsli");
}

} // namespace

String RegolithExportPlugin::_get_name() const {
	return "Regolith";
}

void RegolithExportPlugin::_export_begin(const PackedStringArray &p_features, bool p_is_debug, const String &p_path, uint32_t p_flags) {
	for (const String &file : DirAccess::get_files_at(ADDON_DIR)) {
		if (!is_talus_source(file)) {
			continue;
		}
		const String path = String(ADDON_DIR) + file;
		add_file(path, FileAccess::get_file_as_bytes(path), false);
	}
}
