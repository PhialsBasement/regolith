#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Talus's surface under each pixel, for its material passes (each
// material's own Godot shader, run over these in Godot's opaque pass): the
// position and
// normal its vertex() sees (its root's frame, unmoved), the view normal
// and tangent its fragment() sees, uv, uv2, colour and the root's origin.
// Where Talus is nearest, its normal goes into Godot's normal-roughness
// buffer too, so what reads it before the opaque pass (ambient occlusion,
// indirect light) sees Talus's surface.

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(rgba32f, set = 1, binding = 0) uniform restrict writeonly image2D surface_model; // xyz, w depth
layout(rgba32f, set = 1, binding = 1) uniform restrict writeonly image2D surface_uv; // uv, uv2
layout(rgba16f, set = 1, binding = 2) uniform restrict writeonly image2D surface_normal; // view, w the material + 1 (negative: a back face), 0 for none
layout(rgba16f, set = 1, binding = 3) uniform restrict writeonly image2D surface_model_normal;
layout(rgba16f, set = 1, binding = 4) uniform restrict writeonly image2D surface_tangent; // view, w the binormal's sign
layout(rgba8, set = 1, binding = 5) uniform restrict writeonly image2D surface_color;
layout(rgba32f, set = 1, binding = 6) uniform restrict writeonly image2D surface_node;
layout(rgba16f, set = 1, binding = 7) uniform restrict writeonly image2D surface_uv_dx; // uv, uv2 one pixel across, less here
layout(rgba16f, set = 1, binding = 8) uniform restrict writeonly image2D surface_uv_dy; // the same one pixel down
layout(rgba8, set = 1, binding = 9) uniform restrict writeonly image2D normal_roughness; // Godot's
layout(set = 1, binding = 10) uniform sampler2D scene_depth; // Godot's, with Talus's in it

layout(push_constant, std430) uniform Push {
	uvec4 flags; // x: normal_roughness is Godot's (1), or a stand-in (0)
} p;

// what Godot's normal-roughness buffer gets for Talus: its roughness isn't
// known before the material passes, and foliage is rough
const float GI_ROUGHNESS = 1.0;
// Godot keeps a static surface's roughness under 0.5 (above: dynamic)
const float STATIC_ROUGHNESS_SCALE = 127.0 / 255.0;

// The material's inputs at the surface, the instance's root's frame for
// the position and normal vertex() reads, the view's for the tangent.
struct SurfaceInputs {
	vec3 rest;
	vec3 rest_normal;
	vec4 tangent;
	VertexInputs vertex;
	vec4 uvs_dx, uvs_dy; // uv, uv2 one pixel across and down, less here
};

// the triangle's barycentrics where pixel p_pixel's ray meets its plane;
// p_fallback where the ray runs along it
vec3 weights_at(DrawnTriangle p_d, vec2 p_pixel, vec3 p_fallback) {
	vec2 ndc = (p_pixel + 0.5) * params.viewport.zw * 2.0 - 1.0;
	vec4 h = params.inv_proj * vec4(ndc, 1.0, 1.0);
	vec3 ray = h.xyz / h.w;
	vec3 n = cross(p_d.moved[1] - p_d.moved[0], p_d.moved[2] - p_d.moved[0]);
	float along = dot(n, ray);
	if (along * along < 1e-12 * dot(n, n) * dot(ray, ray)) {
		return p_fallback;
	}
	return barycentric(ray * (dot(n, p_d.moved[0]) / along), p_d.moved[0], p_d.moved[1], p_d.moved[2]);
}

vec4 uvs_at(vec3 p_b, VertexInputs p_a0, VertexInputs p_a1, VertexInputs p_a2) {
	return p_b.x * vec4(p_a0.uv, p_a0.uv2) + p_b.y * vec4(p_a1.uv, p_a1.uv2) + p_b.z * vec4(p_a2.uv, p_a2.uv2);
}

SurfaceInputs triangle_inputs(VisibleSurface p_s, Cluster p_c, mat4x3 p_to_root, ivec2 p_pixel) {
	DrawnTriangle d = drawn_triangle(p_s.entry.x, p_c, visible_element(p_s), p_s.position);
	uvec3 v = d.vertices;
	vec3 b = d.weights;
	vec3 rest = b.x * vertex_position(v.x) + b.y * vertex_position(v.y) + b.z * vertex_position(v.z);
	VertexInputs a0 = vertex_inputs(v.x), a1 = vertex_inputs(v.y), a2 = vertex_inputs(v.z);
	SurfaceInputs s;
	// analytic derivatives: the uvs where the next pixels' rays meet the triangle
	vec4 here = uvs_at(b, a0, a1, a2);
	s.uvs_dx = uvs_at(weights_at(d, vec2(p_pixel) + vec2(1.0, 0.0), b), a0, a1, a2) - here;
	s.uvs_dy = uvs_at(weights_at(d, vec2(p_pixel) + vec2(0.0, 1.0), b), a0, a1, a2) - here;
	s.rest = p_to_root * vec4(to_view(p_s.entry.x, rest), 1.0);
	s.rest_normal = normalize(mat3(p_to_root) * normal_to_view(p_s.entry.x, drawn_normal(d)));
	s.tangent = vec4(normal_to_view(p_s.entry.x, b.x * a0.tangent.xyz + b.y * a1.tangent.xyz + b.z * a2.tangent.xyz), a0.tangent.w);
	s.vertex.uv = b.x * a0.uv + b.y * a1.uv + b.z * a2.uv;
	s.vertex.uv2 = b.x * a0.uv2 + b.y * a1.uv2 + b.z * a2.uv2;
	s.vertex.color = b.x * a0.color + b.y * a1.color + b.z * a2.color;
	return s;
}

SurfaceInputs voxel_inputs(VisibleSurface p_s, Cluster p_c, mat4x3 p_to_root) {
	vec3 rest;
	Voxel v = drawn_voxel(p_s.entry.x, p_c, visible_element(p_s), p_s.position, rest);
	SurfaceInputs s;
	s.rest = p_to_root * vec4(to_view(p_s.entry.x, rest), 1.0);
	s.rest_normal = normalize(mat3(p_to_root) * p_s.normal);
	// a voxel has no tangent: any across its normal
	vec3 across = abs(p_s.normal.y) < 0.99 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
	s.tangent = vec4(normalize(cross(across, p_s.normal)), 1.0);
	s.vertex.uv = v.uvs.xy;
	s.vertex.uv2 = v.uvs.zw;
	s.vertex.color = v.color;
	// a voxel's uv is one point of its surface: sampled there, unfiltered
	s.uvs_dx = vec4(0.0);
	s.uvs_dy = vec4(0.0);
	return s;
}

// p_normal as Godot's normal-roughness buffer holds it: scaled to touch
// the unit cube (Godot normalizes it back), and a static roughness
vec4 encoded_normal_roughness(vec3 p_normal) {
	vec3 a = abs(p_normal);
	vec3 cube = p_normal / max(max(a.x, a.y), a.z);
	return vec4(cube * 0.5 + 0.5, GI_ROUGHNESS * STATIC_ROUGHNESS_SCALE);
}

void main() {
	ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
	if (any(greaterThanEqual(pix, ivec2(params.viewport.xy)))) {
		return;
	}
	VisibleSurface s;
	if (!visible_surface(pix, s)) {
		imageStore(surface_normal, pix, vec4(0.0)); // no material here
		return;
	}
	Cluster c = clusters[s.entry.y];
	uint root = instance_root(s.entry.x);
	mat4x3 to_root = view_to_model(root);
	SurfaceInputs inputs = is_voxel(c) ? voxel_inputs(s, c, to_root) : triangle_inputs(s, c, to_root, pix);
	float material = float(floatBitsToUint(c.errors.z) + 1u);
	imageStore(surface_model, pix, vec4(inputs.rest, s.depth));
	imageStore(surface_uv, pix, vec4(inputs.vertex.uv, inputs.vertex.uv2));
	imageStore(surface_normal, pix, vec4(s.normal, s.front ? material : -material));
	imageStore(surface_model_normal, pix, vec4(inputs.rest_normal, 0.0));
	imageStore(surface_tangent, pix, inputs.tangent);
	imageStore(surface_color, pix, inputs.vertex.color);
	imageStore(surface_node, pix, vec4(node_world(root), 1.0));
	imageStore(surface_uv_dx, pix, inputs.uvs_dx);
	imageStore(surface_uv_dy, pix, inputs.uvs_dy);
	if (p.flags.x != 0u && s.depth >= texelFetch(scene_depth, pix, 0).r) {
		imageStore(normal_roughness, pix, encoded_normal_roughness(s.normal));
	}
}
