#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The pages asked for, given physical pages by the page cache, in three
// steps:
//   KEEP (per virtual page): one last frame had at the same place (the
//     level scrolled) keeps its physical page and the depth of what
//     doesn't move;
//   FREE (per physical page): those nobody kept form the free list;
//   TAKE (per virtual page): the rest take one from it, to be drawn;
//   CLEAR (a workgroup per physical page): the layer of what moves, of
//     every page in use, and both layers of those taken, cleared to the
//     farthest depth (0, reverse-z).
// Each page's flags (what asked for it, and PAGE_UNCACHED where it is
// drawn this frame) go into the page pyramid's first mip.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(push_constant, std430) uniform Push {
	uvec4 step; // x: STEP_*
} p;

const uint STEP_KEEP = 0u;
const uint STEP_FREE = 1u;
const uint STEP_TAKE = 2u;
const uint STEP_CLEAR = 3u;
// a page asked for that kept none: TAKE gives it one
const uint WANTS_PAGE = 0xfffffffeu;

void set_flags(uint p_i, uint p_flags) {
	page_mips[page_mip_offset(p_i / VSM_PAGES, 0u) + p_i % VSM_PAGES] = p_flags;
}

// the physical page last frame had where virtual page p_i is now, or NO_PAGE
uint kept_page(uint p_i) {
	uint level = p_i / VSM_PAGES;
	ivec4 scroll = shadow.scroll[level];
	if (shadow.cache.y == 0u || scroll.z == 0) {
		return NO_PAGE;
	}
	ivec2 at = ivec2(p_i % VSM_PAGES_XY, (p_i % VSM_PAGES) / VSM_PAGES_XY) + scroll.xy;
	if (any(lessThan(at, ivec2(0))) || any(greaterThanEqual(at, ivec2(VSM_PAGES_XY)))) {
		return NO_PAGE;
	}
	return previous_page_table[page_index(level, uvec2(at))];
}

void keep(uint p_i) {
	uint asked = page_table[p_i];
	if (asked == 0u) {
		page_table[p_i] = NO_PAGE;
		set_flags(p_i, 0u);
		return;
	}
	uint page = kept_page(p_i);
	if (page == NO_PAGE) {
		page_table[p_i] = WANTS_PAGE;
		set_flags(p_i, asked | PAGE_UNCACHED);
		return;
	}
	physical[page] = shadow.cache.x; // kept this frame
	page_table[p_i] = page;
	set_flags(p_i, asked);
}

void free_unkept(uint p_page) {
	physical[physical_at(PHYSICAL_FRESH, p_page)] = 0u;
	if (physical_frame(p_page) == shadow.cache.x) {
		return;
	}
	physical[physical_at(PHYSICAL_FREE, atomicAdd(free_count, 1u))] = p_page;
}

void take(uint p_i) {
	if (page_table[p_i] != WANTS_PAGE) {
		return;
	}
	uint slot = atomicAdd(taken_count, 1u);
	if (slot >= free_count) {
		atomicAdd(pages_overflowed, 1u);
		page_table[p_i] = NO_PAGE;
		set_flags(p_i, 0u);
		return;
	}
	uint page = physical[physical_at(PHYSICAL_FREE, slot)];
	physical[page] = shadow.cache.x;
	physical[physical_at(PHYSICAL_FRESH, page)] = 1u;
	page_table[p_i] = page;
	atomicAdd(pages_allocated, 1u);
}

void clear_page(uint p_page) {
	if (p_page >= shadow.pool.x || physical_frame(p_page) != shadow.cache.x) {
		return; // not in use this frame
	}
	bool taken = physical[physical_at(PHYSICAL_FRESH, p_page)] != 0u;
	uvec2 corner = uvec2(p_page % shadow.pool.y, p_page / shadow.pool.y) * VSM_PAGE_SIZE;
	for (uint t = gl_LocalInvocationID.x; t < VSM_PAGE_SIZE * VSM_PAGE_SIZE; t += gl_WorkGroupSize.x) {
		ivec2 texel = ivec2(corner + uvec2(t % VSM_PAGE_SIZE, t / VSM_PAGE_SIZE));
		imageStore(shadow_dynamic, texel, uvec4(0u));
		if (taken) {
			imageStore(shadow_pool, texel, uvec4(0u));
		}
	}
}

void main() {
	uint i = gl_GlobalInvocationID.x;
	if (p.step.x == STEP_CLEAR) {
		clear_page(gl_WorkGroupID.x);
		return;
	}
	if (p.step.x == STEP_FREE) {
		if (i < shadow.pool.x) {
			free_unkept(i);
		}
		return;
	}
	if (i >= uint(shadow.clipmap.y) * VSM_PAGES) {
		return;
	}
	if (p.step.x == STEP_KEEP) {
		keep(i);
		return;
	}
	take(i);
}
