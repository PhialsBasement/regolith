// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <godot_cpp/classes/editor_export_plugin.hpp>

namespace godot {

// Packs Talus's shader sources into every export. Talus compiles them in the
// game, with each mesh's own material code in them; an export would hold only
// the importer's SPIR-V, which has none.
class RegolithExportPlugin : public EditorExportPlugin {
	GDCLASS(RegolithExportPlugin, EditorExportPlugin)

public:
	String _get_name() const override;
	void _export_begin(const PackedStringArray &p_features, bool p_is_debug, const String &p_path, uint32_t p_flags) override;

protected:
	static void _bind_methods() {}
};

} // namespace godot
