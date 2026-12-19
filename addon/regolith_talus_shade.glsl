// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The visibility image into Godot's frame: each covered pixel's triangle
// lit once, with its colour and depth written (depth tested against
// Godot's, so terrain in front still hides it).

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

layout(location = 0) out vec4 frag_color;

const uint DEBUG_CLUSTERS = 1u;
const uint DEBUG_TRIANGLES = 2u;

vec3 hue(uint p_n) {
	uint h = p_n * 2654435761u;
	return vec3(h & 0xffu, (h >> 8) & 0xffu, (h >> 16) & 0xffu) / 255.0;
}

// p_p's barycentric coordinates in the triangle, all in view space
vec3 barycentric(vec3 p_p, vec3 p_v0, vec3 p_v1, vec3 p_v2) {
	vec3 e1 = p_v1 - p_v0, e2 = p_v2 - p_v0, d = p_p - p_v0;
	float d00 = dot(e1, e1), d01 = dot(e1, e2), d11 = dot(e2, e2);
	float d20 = dot(d, e1), d21 = dot(d, e2);
	float inv = 1.0 / (d00 * d11 - d01 * d01);
	float b1 = (d11 * d20 - d01 * d21) * inv;
	float b2 = (d00 * d21 - d01 * d20) * inv;
	return vec3(1.0 - b1 - b2, b1, b2);
}

void main() {
	ivec2 pix = ivec2(gl_FragCoord.xy);
	uint64_t value = imageLoad(vis_image, pix).x;
	if (value == 0ul) {
		discard;
	}
	float depth = uintBitsToFloat(uint(value >> 32));
	uint id = uint(value);
	uint slot = id >> TRIANGLE_BITS;
	uint triangle = id & ((1u << TRIANGLE_BITS) - 1u);
	uvec2 entry = visible[slot];
	Cluster c = clusters[entry.y];
	uvec3 t = cluster_triangle(c, triangle);
	uvec3 v = uvec3(cluster_vertex(c, t.x), cluster_vertex(c, t.y), cluster_vertex(c, t.z));
	vec2 ndc = gl_FragCoord.xy * params.viewport.zw * 2.0 - 1.0;
	vec4 h = params.inv_proj * vec4(ndc, depth, 1.0);
	vec3 b = barycentric(h.xyz / h.w, to_view(entry.x, vertex_position(v.x)), to_view(entry.x, vertex_position(v.y)),
			to_view(entry.x, vertex_position(v.z)));
	vec3 n = normal_to_view(entry.x, b.x * vertex_normal(v.x) + b.y * vertex_normal(v.y) + b.z * vertex_normal(v.z));
	vec3 albedo = params.albedo.rgb;
	if (params.counts.w == DEBUG_CLUSTERS) {
		albedo = hue(entry.y * 7919u + entry.x);
	} else if (params.counts.w == DEBUG_TRIANGLES) {
		albedo = hue(id);
	}
	vec3 light = params.sun_color.rgb * params.sun.w * max(dot(n, params.sun.xyz), 0.0) + params.ambient.rgb;
	frag_color = vec4(albedo * light, 1.0);
	gl_FragDepth = depth;
}
