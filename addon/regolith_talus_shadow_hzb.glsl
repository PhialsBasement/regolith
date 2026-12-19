#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The shadow HZB of the pages in use this frame, which next frame's shadow
// cull tests against: a workgroup per physical page,
// all its mips at once: mip 0 the farthest depth from the sun (reverse-z:
// least) of each 2 x 2 pool texels, each next mip of each 2 x 2 of the one
// below, to one texel per page. Pages not in use are skipped: next frame's
// cull reads only pages this frame's page table maps.

layout(local_size_x = 256, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

// the HZB's mips, VSM_HZB_MIPS of them, mip 0 first
layout(r32f, set = 1, binding = 0) uniform restrict writeonly image2D hzb_mips[VSM_HZB_MIPS];

// the mip being made's texels of this page, a mip's worth at most (64 x 64)
shared float page_hzb[VSM_PAGE_SIZE / 2u * VSM_PAGE_SIZE / 2u];

void main() {
	uint page = gl_WorkGroupID.x;
	if (page >= shadow.pool.x || physical_frame(page) != shadow.cache.x) {
		return; // not in use this frame
	}
	uint thread = gl_LocalInvocationID.x;
	uvec2 corner = uvec2(page % shadow.pool.y, page / shadow.pool.y) * VSM_PAGE_SIZE;
	uint side = VSM_PAGE_SIZE / 2u;
	// mip 0 from the pool
	for (uint t = thread; t < side * side; t += gl_WorkGroupSize.x) {
		uvec2 at = uvec2(t % side, t / side);
		ivec2 s = ivec2(corner + 2u * at);
		float farthest = min(min(pool_depth(s), pool_depth(s + ivec2(1, 0))), min(pool_depth(s + ivec2(0, 1)), pool_depth(s + ivec2(1, 1))));
		page_hzb[t] = farthest;
		imageStore(hzb_mips[0], ivec2(corner / 2u + at), vec4(farthest));
	}
	barrier();
	// each next mip from the one below, in shared memory
	for (uint mip = 1u; mip < VSM_HZB_MIPS; mip++) {
		uint below = side;
		side /= 2u;
		float made[(VSM_PAGE_SIZE / 4u * VSM_PAGE_SIZE / 4u + 255u) / 256u];
		for (uint t = thread, k = 0u; t < side * side; t += gl_WorkGroupSize.x, k++) {
			uvec2 at = uvec2(t % side, t / side);
			uint s = 2u * at.y * below + 2u * at.x;
			made[k] = min(min(page_hzb[s], page_hzb[s + 1u]), min(page_hzb[s + below], page_hzb[s + below + 1u]));
			imageStore(hzb_mips[mip], ivec2((corner >> (mip + 1u)) + at), vec4(made[k]));
		}
		barrier();
		for (uint t = thread, k = 0u; t < side * side; t += gl_WorkGroupSize.x, k++) {
			page_hzb[t] = made[k];
		}
		barrier();
	}
}
