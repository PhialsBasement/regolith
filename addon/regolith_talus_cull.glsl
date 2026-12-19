#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Which clusters to draw: for every instance and cluster, the cluster
// whose own error looks under the threshold while its parent's doesn't
// (one cut through the hierarchy), in view and not behind Godot's depth.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(set = 0, binding = 9) uniform sampler2D pyramid;

// a sphere at or behind the near plane looks infinitely coarse
const float NEAR_ERROR_PX = 1e30;

// p_error (m, in the mesh) over the sphere's nearest point, in pixels
float error_pixels(uint p_instance, vec4 p_sphere, float p_error) {
	float scale = instances[p_instance].scale.x;
	vec3 c = to_view(p_instance, p_sphere.xyz);
	float distance = length(c) - p_sphere.w * scale;
	if (distance <= params.lod.z) {
		return NEAR_ERROR_PX;
	}
	return p_error * scale / distance * params.lod.x;
}

vec4 proj_row(int p_i) {
	return vec4(params.proj[0][p_i], params.proj[1][p_i], params.proj[2][p_i], params.proj[3][p_i]);
}

bool outside_view(vec3 p_c, float p_r) {
	vec4 w = proj_row(3);
	// the four side planes of the frustum, from the clip-space rows
	for (int i = 0; i < 2; i++) {
		vec4 row = proj_row(i);
		for (float s = -1.0; s <= 1.0; s += 2.0) {
			vec4 plane = w + s * row;
			if (dot(plane.xyz, p_c) + plane.w < -p_r * length(plane.xyz)) {
				return true;
			}
		}
	}
	return p_c.z - p_r > -params.lod.z; // wholly behind the near plane
}

// Hidden behind what Godot has drawn: the sphere's nearest depth is
// farther than the farthest depth anywhere in its screen rectangle.
bool behind_depth(vec3 p_c, float p_r) {
	if (p_c.z + p_r > -params.lod.z) {
		return false; // reaches the near plane: no rectangle to test
	}
	vec2 lo = vec2(1e30), hi = vec2(-1e30);
	for (int k = 0; k < 8; k++) {
		vec3 corner = p_c + p_r * vec3((k & 1) != 0 ? 1.0 : -1.0, (k & 2) != 0 ? 1.0 : -1.0, (k & 4) != 0 ? 1.0 : -1.0);
		vec4 clip = params.proj * vec4(corner, 1.0);
		vec2 ndc = clip.xy / clip.w;
		lo = min(lo, ndc);
		hi = max(hi, ndc);
	}
	vec4 near_clip = params.proj * vec4(0.0, 0.0, p_c.z + p_r, 1.0);
	float nearest_depth = near_clip.z / near_clip.w;
	// the rectangle in pyramid texels, then the level where it spans at most two
	vec2 t_lo = max((lo * 0.5 + 0.5) * params.viewport.xy * params.pyramid.z, vec2(0.0));
	vec2 t_hi = min((hi * 0.5 + 0.5) * params.viewport.xy * params.pyramid.z, params.pyramid.xy - 1.0);
	if (any(greaterThan(t_lo, t_hi))) {
		return false;
	}
	float span = max(t_hi.x - t_lo.x, t_hi.y - t_lo.y);
	int level = int(ceil(log2(max(span, 1.0))));
	if (level >= int(params.counts.z)) {
		return false;
	}
	ivec2 a = ivec2(t_lo) >> level;
	ivec2 b = ivec2(t_hi) >> level;
	float farthest = min(min(texelFetch(pyramid, a, level).r, texelFetch(pyramid, ivec2(b.x, a.y), level).r),
			min(texelFetch(pyramid, ivec2(a.x, b.y), level).r, texelFetch(pyramid, b, level).r));
	return nearest_depth < farthest;
}

void main() {
	uint cluster = gl_GlobalInvocationID.x;
	uint instance = gl_GlobalInvocationID.y;
	if (cluster >= uint(params.lod.w) || instance >= params.counts.x) {
		return;
	}
	Cluster c = clusters[cluster];
	float threshold = params.lod.y;
	if (error_pixels(instance, c.lod_bounds, c.errors.x) > threshold) {
		return; // too coarse: finer clusters stand for it
	}
	if (error_pixels(instance, c.parent_lod_bounds, c.errors.y) <= threshold) {
		return; // its coarser parent is fine enough
	}
	vec3 centre = to_view(instance, c.bounds.xyz);
	float radius = c.bounds.w * instances[instance].scale.x;
	if (outside_view(centre, radius) || behind_depth(centre, radius)) {
		return;
	}
	uint slot = atomicAdd(visible_count, 1u);
	if (slot < params.counts.y) {
		visible[slot] = uvec2(instance, cluster);
	}
}
