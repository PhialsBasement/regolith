#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The sun's pages made ready to be asked for (0: not asked), and the
// shadow walk's counters reset. Run with the shadow pass's buffers.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

void main() {
	uint i = gl_GlobalInvocationID.x;
	if (i == 0u) {
		pages_allocated = 0u;
		pages_overflowed = 0u;
		free_count = 0u;
		taken_count = 0u;
		visible_count = 0u;
		placed_count = 0u;
		dropped_count = 0u;
		visible_first = 0u;
		draw_vertex_count = 0u;
		draw_instance_count = 1u;
		draw_first_vertex = 0u;
		draw_first_instance = 0u;
		out_count = 0u; // the walk's first level writes here
	}
	if (i >= uint(shadow.clipmap.y) * VSM_PAGES) {
		return;
	}
	page_table[i] = 0u;
	// the receiver mask's mip 0: four words a page (two a side)
	uint level = i / VSM_PAGES;
	uvec2 page = uvec2(i % VSM_PAGES_XY, (i % VSM_PAGES) / VSM_PAGES_XY);
	uint words_per_page = RECEIVER_SIDE / VSM_PAGES_XY;
	for (uint w = 0u; w < words_per_page * words_per_page; w++) {
		uvec2 word = page * words_per_page + uvec2(w % words_per_page, w / words_per_page);
		receiver_words[receiver_index(level, 0u, word)] = 0u;
	}
}
