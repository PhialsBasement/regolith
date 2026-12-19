#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Between two levels of the walk: the next level's workgroups, one thread
// per queued node, and its output queue emptied.

layout(local_size_x = 1, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(set = 0, binding = 15, std430) restrict writeonly buffer Dispatch {
	uvec4 dispatch;
};

// regolith_talus_cull.glsl's workgroup size
const uint WALK_LOCAL = 64u;

void main() {
	uint queued = min(in_count, params.walk.x);
	dispatch = uvec4((queued + WALK_LOCAL - 1u) / WALK_LOCAL, 1u, 1u, 0u);
	out_count = 0u;
}
