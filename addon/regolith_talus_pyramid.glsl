#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// One level of the depth pyramid: each texel the farthest depth (the
// smallest, reverse-z) of the level below it covers, so a cluster nearer
// than a texel's depth is never wrongly hidden. Odd sizes take the extra
// row and column into the last texel.

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

layout(set = 0, binding = 0) uniform sampler2D source;
layout(r32f, set = 0, binding = 1) uniform restrict writeonly image2D target;

layout(push_constant, std430) uniform Push {
	ivec2 source_size;
	ivec2 target_size;
} p;

void main() {
	ivec2 t = ivec2(gl_GlobalInvocationID.xy);
	if (t.x >= p.target_size.x || t.y >= p.target_size.y) {
		return;
	}
	ivec2 first = 2 * t;
	// the last texel of an odd row or column reaches one further
	ivec2 last = first + 1 + ivec2(equal(t, p.target_size - 1)) * (p.source_size & 1);
	last = min(last, p.source_size - 1);
	float farthest = 1.0;
	for (int y = first.y; y <= last.y; y++) {
		for (int x = first.x; x <= last.x; x++) {
			farthest = min(farthest, texelFetch(source, ivec2(x, y), 0).r);
		}
	}
	imageStore(target, t, vec4(farthest));
}
