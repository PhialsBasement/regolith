#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// A new frame: no clusters chosen, nothing drawn.

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

void main() {
	ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
	if (pix == ivec2(0)) {
		visible_count = 0u;
		placed_count = 0u;
		dropped_count = 0u;
		visible_first = 0u;
		occluded_count = 0u;
		draw_vertex_count = 0u;
		draw_instance_count = 1u;
		draw_first_vertex = 0u;
		draw_first_instance = 0u;
		out_count = 0u; // the walk's first level writes here
	}
	if (pix.x >= int(params.viewport.x) || pix.y >= int(params.viewport.y)) {
		return;
	}
	imageStore(vis_image, pix, u64vec4(0ul));
}
