// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The visibility image's depth into Godot's depth buffer, right after
// Godot's depth prepass: what reads depth before the lit pass (ambient
// occlusion, indirect light, fog) sees Talus, and Godot's lit pass skips
// what Talus hides.

#[vertex]
#version 450

void main() {
	// one triangle over the whole screen
	vec2 uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);
}

#[fragment]
#version 450

#include "regolith_talus_common.glsli"

void main() {
	uint64_t value = imageLoad(vis_image, ivec2(gl_FragCoord.xy)).x;
	if (value == 0ul) {
		discard;
	}
	gl_FragDepth = uintBitsToFloat(uint(value >> 32));
}
