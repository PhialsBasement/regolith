#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// After Godot's opaque pass, where Talus is nearest: its motion vectors
// (its material passes are one triangle over the screen, whose own are
// meaningless), as Godot's: from last frame's camera, less each frame's
// TAA jitter, in half clip units; and, in a debug view, its clusters or
// triangles in colour over its material's.

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(rg16f, set = 1, binding = 0) uniform restrict writeonly image2D velocity; // Godot's, or a stand-in
layout(set = 1, binding = 1) uniform sampler2D scene_depth;
layout(rgba16f, set = 1, binding = 2) uniform restrict image2D scene_color;

layout(push_constant, std430) uniform Push {
	uvec4 flags; // x: velocity is Godot's (1), or a stand-in (0)
} p;

const uint DEBUG_CLUSTERS = 1u;
const uint DEBUG_TRIANGLES = 2u;

vec3 hue(uint p_n) {
	uint h = p_n * 2654435761u;
	return vec3(h & 0xffu, (h >> 8) & 0xffu, (h >> 16) & 0xffu) / 255.0;
}

// the pixel's motion since last frame, as Godot's opaque pass writes it
vec2 motion(VisibleSurface p_s, vec2 p_ndc) {
	vec4 previous = params.to_previous_clip * vec4(p_s.position, 1.0);
	vec2 jitter = godot_scene[GODOT_SCENE_TIME].zw;
	vec2 previous_jitter = godot_scene[GODOT_SCENE_VEC4S + GODOT_SCENE_TIME].zw;
	return ((previous.xy / previous.w - previous_jitter) - (p_ndc - jitter)) * 0.5;
}

void main() {
	ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
	if (any(greaterThanEqual(pix, ivec2(params.viewport.xy)))) {
		return;
	}
	VisibleSurface s;
	if (!visible_entry(pix, s) || s.depth < texelFetch(scene_depth, pix, 0).r) {
		return; // no Talus here, or something of Godot's is nearer
	}
	if (p.flags.x != 0u) {
		vec2 ndc = (vec2(pix) + 0.5) * params.viewport.zw * 2.0 - 1.0;
		imageStore(velocity, pix, vec4(motion(s, ndc), 0.0, 0.0));
	}
	if (params.counts.w == DEBUG_CLUSTERS) {
		imageStore(scene_color, pix, vec4(hue(s.entry.y * 7919u + s.entry.x), 1.0));
	} else if (params.counts.w == DEBUG_TRIANGLES) {
		imageStore(scene_color, pix, vec4(hue(s.id), 1.0));
	}
}
