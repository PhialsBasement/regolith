#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Each pixel asks for the page under it in its clipmap level; the coarse
// levels' pages at the camera are always asked for, so a ray off the asked
// pages still finds coarse shadow.

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

#include "regolith_talus_shadow.glsli"

// the four pages around the camera's texel in p_level
void ask_around_camera(uint p_level) {
	vec2 at = level_uvz(p_level, vec3(0.0)).xy * float(VSM_PAGES_XY) - 0.5;
	for (int k = 0; k < 4; k++) {
		vec2 page = vec2((k & 1) != 0 ? ceil(at.x) : floor(at.x), (k & 2) != 0 ? ceil(at.y) : floor(at.y));
		if (all(greaterThanEqual(page, vec2(0.0))) && all(lessThan(page, vec2(VSM_PAGES_XY)))) {
			atomicOr(page_table[page_index(p_level, uvec2(page))], PAGE_COARSE);
		}
	}
}

// the coarse levels, and the last level always (for clouds and sky)
void ask_coarse_pages() {
	for (uint level = shadow.coarse.x; level <= shadow.coarse.y && level < level_count(); level++) {
		ask_around_camera(level);
	}
	ask_around_camera(level_count() - 1u);
}

void main() {
	ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
	if (pix == ivec2(0)) {
		ask_coarse_pages();
	}
	if (pix.x >= int(params.viewport.x) || pix.y >= int(params.viewport.y)) {
		return;
	}
	float depth = screen_depth(pix);
	if (depth <= 0.0) {
		return; // the sky
	}
	vec3 view = view_position(vec2(pix) + 0.5, depth);
	uint level = clipmap_level(view);
	if (level >= level_count()) {
		return;
	}
	vec2 uv = level_uvz(level, to_light(view)).xy;
	if (inside_level(uv)) {
		atomicOr(page_table[page_at(level, uv)], PAGE_DETAIL);
		// the receiver mask's block under this pixel
		uvec2 block = uvec2(uv * VSM_TEXELS_XY) / RECEIVER_BLOCK_TEXELS;
		uvec2 bit = block % RECEIVER_WORD_BLOCKS;
		atomicOr(receiver_words[receiver_index(level, 0u, block / RECEIVER_WORD_BLOCKS)], 1u << (bit.y * RECEIVER_WORD_BLOCKS + bit.x));
	}
}
