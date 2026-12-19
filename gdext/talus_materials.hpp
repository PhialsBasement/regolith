// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/string.hpp>

#include "regolith/talus.hpp"

// Godot materials for Talus: what its raster needs (the opacity mask of a
// masked material, and the material's vertex offset, compiled into the
// raster), and what shades a pixel (the material's own shader, run per
// pixel over Talus's resolved surface in Godot's opaque pass).
namespace godot::talus_materials {

// A masked material's mask: alpha of a texture at UV, drawn where it reaches threshold.
struct Mask {
	Ref<Texture2D> texture;
	float threshold = 0.0f;
	bool masked() const { return texture.is_valid() && threshold > 0.0f; }
};

// A Godot shader's source, its #include lines inlined and comments taken
// out; empty for anything but a ShaderMaterial (a BaseMaterial3D's
// generated shader isn't reachable from an extension).
std::string shader_source(const Ref<Material> &p_material);

Mask mask_of(const Ref<Material> &p_material);
bool double_sided(const Ref<Material> &p_material);
// p_material's mask as the bake samples it; false (r_warning set where it
// has one Talus can't read) for none
bool alpha_mask(const Ref<Material> &p_material, regolith::talus::AlphaMask &r_mask, String &r_warning);
// p_material's colour on average (linear), for what sees it from afar (SDFGI)
Color average_albedo(const Ref<Material> &p_material);

// GLSL for Talus's raster: talus_material_offset(material, VERTEX, NORMAL,
// COLOR, UV, UV2, NODE_POSITION_WORLD, TIME), each material's vertex()
// as it moves VERTEX (its uniforms as constants of their current values).
// r_moves[i]: material i's vertex() moves vertices; r_warnings: what
// couldn't be compiled (that material then doesn't move).
std::string offset_glsl(const std::vector<Ref<Material>> &p_materials, std::vector<bool> &r_moves, std::string &r_warnings);

// What Talus's raster needs of a mesh's materials: made on the main
// thread, read on the render thread.
struct RasterMaterials {
	static constexpr uint32_t NO_MASK = 0xffffffffu; // as regolith_talus_common.glsli's
	struct Entry {
		uint32_t moves = 0; // its vertex() moves vertices
		uint32_t mask_offset = NO_MASK; // its mask's first word in mask_bits
		uint32_t mask_width = 0, mask_height = 0;
	};
	std::string offset_glsl;
	std::vector<uint32_t> mask_bits; // a bit per texel, row by row, set where drawn
	std::vector<Entry> entries; // one per material
};
// p_materials (null where a material has none) for the raster; r_warnings: what it can't do
RasterMaterials raster_materials(const std::vector<Ref<Material>> &p_materials, String &r_warnings);

// The textures of Talus's resolved surface a material pass reads, as
// regolith_talus_resolve.glsl writes them, and the pass's uniform for each.
enum Surface {
	SURFACE_MODEL, // the position vertex() sees (unmoved, its root's frame), w depth
	SURFACE_UV, // uv, uv2
	SURFACE_NORMAL, // view, w the material + 1 (negative: a back face), 0 for none
	SURFACE_MODEL_NORMAL, // the normal vertex() sees
	SURFACE_TANGENT, // view, w the binormal's sign
	SURFACE_COLOR,
	SURFACE_NODE, // the root's origin in the world
	SURFACE_UV_DX, // uv, uv2 one pixel across less here (analytic derivatives)
	SURFACE_UV_DY, // the same one pixel down
	SURFACE_COUNT,
};
extern const char *const SURFACE_UNIFORMS[SURFACE_COUNT];

// p_material's shader as a material pass for Talus material p_index: a
// full-screen draw that, where Talus's surface has that material, runs
// the material's vertex() for its varyings and its fragment() on the
// surface, so Godot lights, shadows and fogs it as its own. Its coverage
// is the raster's (its ALPHA is dropped). Its parameters are p_material's;
// set the SURFACE_UNIFORMS. Null, with r_error, if the shader can't be
// read; r_warnings: what of it the pass can't give.
Ref<ShaderMaterial> material_pass(const Ref<Material> &p_material, int p_index, String &r_error, String &r_warnings);

// A plain material of colour p_albedo (linear), for a Talus material without a Godot one.
Ref<ShaderMaterial> plain_material(const Color &p_albedo);

} // namespace godot::talus_materials
