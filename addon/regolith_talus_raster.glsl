#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The chosen clusters into the visibility image, in compute: one cluster
// per workgroup at a time, one triangle per thread. Each covered pixel
// keeps the nearest triangle by one 64-bit atomic max of its depth (high
// bits, reverse-z: larger is nearer) and its id (low bits).

layout(local_size_x = 128, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

// the cluster's vertices in view space, shared by its triangles
shared vec3 cluster_view[255];

vec3 to_screen(vec3 p_view) {
	vec4 clip = params.proj * vec4(p_view, 1.0);
	return vec3((clip.xy / clip.w * 0.5 + 0.5) * params.viewport.xy, clip.z / clip.w);
}

float edge(vec2 p_a, vec2 p_b, vec2 p_p) {
	return (p_b.x - p_a.x) * (p_p.y - p_a.y) - (p_b.y - p_a.y) * (p_p.x - p_a.x);
}

void draw_triangle(vec3 p_v0, vec3 p_v1, vec3 p_v2, uint p_id) {
	// facing away (the camera is at the origin), or reaching the near plane
	if (dot(cross(p_v1 - p_v0, p_v2 - p_v0), p_v0) >= 0.0) {
		return;
	}
	if (max(max(p_v0.z, p_v1.z), p_v2.z) > -params.lod.z) {
		return;
	}
	vec3 s0 = to_screen(p_v0), s1 = to_screen(p_v1), s2 = to_screen(p_v2);
	float area = edge(s0.xy, s1.xy, s2.xy);
	if (abs(area) < 1e-12) {
		return;
	}
	// pixel centres sit at +0.5
	ivec2 lo = max(ivec2(ceil(min(min(s0.xy, s1.xy), s2.xy) - 0.5)), ivec2(0));
	ivec2 hi = min(ivec2(floor(max(max(s0.xy, s1.xy), s2.xy) - 0.5)), ivec2(params.viewport.xy) - 1);
	float inv_area = 1.0 / area;
	for (int y = lo.y; y <= hi.y; y++) {
		for (int x = lo.x; x <= hi.x; x++) {
			vec2 p = vec2(x, y) + 0.5;
			float b0 = edge(s1.xy, s2.xy, p) * inv_area;
			float b1 = edge(s2.xy, s0.xy, p) * inv_area;
			float b2 = 1.0 - b0 - b1;
			if (b0 < 0.0 || b1 < 0.0 || b2 < 0.0) {
				continue;
			}
			float depth = b0 * s0.z + b1 * s1.z + b2 * s2.z;
			if (depth <= 0.0) {
				continue;
			}
			uint64_t value = (uint64_t(floatBitsToUint(depth)) << 32) | uint64_t(p_id);
			imageAtomicMax(vis_image, ivec2(x, y), value);
		}
	}
}

void main() {
	uint count = min(visible_count, params.counts.y);
	uint thread = gl_LocalInvocationID.x;
	for (uint i = gl_WorkGroupID.x; i < count; i += gl_NumWorkGroups.x) {
		uvec2 entry = visible[i];
		Cluster c = clusters[entry.y];
		for (uint v = thread; v < c.range.y; v += gl_WorkGroupSize.x) {
			cluster_view[v] = to_view(entry.x, vertex_position(cluster_vertex(c, v)));
		}
		barrier();
		if (thread < c.range.w) {
			uvec3 t = cluster_triangle(c, thread);
			draw_triangle(cluster_view[t.x], cluster_view[t.y], cluster_view[t.z], (i << TRIANGLE_BITS) | thread);
		}
		barrier();
	}
}
