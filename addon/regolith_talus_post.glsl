#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Around the camera's post pass, so it draws
// only what it adds: before, its entries and hardware triangles start
// where the main pass's end; after, the hardware draw is narrowed to its own.

layout(local_size_x = 1, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(push_constant, std430) uniform Push {
	uvec4 step; // x: 0 before the post pass, 1 after
} p;

const uint BEFORE = 0u;

void main() {
	if (p.step.x == BEFORE) {
		visible_first = min(visible_count, params.counts.y);
		draw_first_vertex = min(draw_vertex_count, uint(params.hardware.x) * 3u);
		return;
	}
	draw_vertex_count = min(draw_vertex_count, uint(params.hardware.x) * 3u) - draw_first_vertex;
}
