#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The raster's dispatch, after the walk: a workgroup per visible entry
// from visible_first on, in rows no longer than a dispatch's width allows.

layout(local_size_x = 1, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(set = 0, binding = 15, std430) restrict writeonly buffer Dispatch {
	uvec4 dispatch;
};

// the most workgroups a dispatch may have along x
const uint MAX_GROUPS_X = 65535u;

void main() {
	uint entries = min(visible_count, params.counts.y) - min(visible_first, min(visible_count, params.counts.y));
	uint width = max(min(entries, MAX_GROUPS_X), 1u);
	dispatch = uvec4(width, (entries + width - 1u) / width, 1u, 0u);
}
