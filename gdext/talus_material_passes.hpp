// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <array>
#include <vector>

#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/texture2drd.hpp>
#include <godot_cpp/variant/rid.hpp>

#include "talus_materials.hpp"

namespace godot {

// Talus's material passes in a Godot scenario: one instance per material,
// a triangle over the screen in its material pass (talus_materials), drawn
// in Godot's opaque pass with everything else. They read the surface
// textures Talus resolves; until those exist they are hidden. Main thread.
class TalusMaterialPasses {
public:
	using SurfaceTextures = std::array<RID, talus_materials::SURFACE_COUNT>;

	~TalusMaterialPasses() { clear(); }
	void build(const std::vector<Ref<ShaderMaterial>> &p_passes, RID p_scenario);
	// the surface the passes read (as TalusRenderer::get_surface gives it)
	void bind(const SurfaceTextures &p_surface);
	void clear();

private:
	void set_visible(bool p_visible);

	std::vector<Ref<ShaderMaterial>> passes_;
	std::vector<RID> instances_;
	RID mesh_;
	std::array<Ref<Texture2DRD>, talus_materials::SURFACE_COUNT> textures_;
	SurfaceTextures bound_;
	bool visible_ = false;
};

} // namespace godot
