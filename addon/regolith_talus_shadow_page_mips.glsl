#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// One mip of every level's page pyramid from the one below: 1 where any
// of its four pages is mapped (what the shadow walk culls against).

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(push_constant, std430) uniform Push {
	uint mip; // 1 and up
} p;

void main() {
	uint side = VSM_PAGES_XY >> p.mip;
	uint i = gl_GlobalInvocationID.x;
	if (i >= uint(shadow.clipmap.y) * side * side) {
		return;
	}
	uint level = i / (side * side);
	uvec2 at = uvec2(i % side, (i % (side * side)) / side);
	uvec2 below = at * 2u;
	uint mapped = page_mip(level, p.mip - 1u, below) | page_mip(level, p.mip - 1u, below + uvec2(1, 0)) |
			page_mip(level, p.mip - 1u, below + uvec2(0, 1)) | page_mip(level, p.mip - 1u, below + uvec2(1, 1));
	page_mips[page_mip_offset(level, p.mip) + at.y * side + at.x] = mapped;
}
