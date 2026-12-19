// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The triangles compute left to the hardware (crossing the near plane,
// or large on screen), drawn by one indirect draw with no attachments:
// the GPU clips and covers, each fragment writes the visibility image
// the same way the compute rasteriser does: where the material moves the
// vertices, and where a masked material's mask covers.

#[vertex]
#version 450

#include "regolith_talus_common.glsli"

layout(location = 0) flat out uint v_id;
layout(location = 1) flat out uint v_instance;
layout(location = 2) flat out ivec2 v_origin; // where the viewport's corner is in the target
layout(location = 3) flat out uint v_material;
layout(location = 4) out vec2 v_uv; // perspective-correct: the GPU interpolates over w

void main() {
	uint slot = uint(gl_VertexIndex) / 3u;
	if (slot >= uint(params.hardware.x)) {
		gl_Position = vec4(0.0); // past a full list: clipped away
		return;
	}
	uint id = hardware[slot];
	uvec2 entry = visible[id >> TRIANGLE_BITS];
	Cluster c = clusters[entry.y];
	uvec3 t = cluster_triangle(c, id & ((1u << TRIANGLE_BITS) - 1u));
	uint corner = uint(gl_VertexIndex) % 3u;
	uint local = corner == 0u ? t.x : (corner == 1u ? t.y : t.z);
	uint vertex = cluster_vertex(c, local);
	v_material = floatBitsToUint(c.errors.z);
	vec3 view = moved_vertex(entry.x, v_material, vertex);
	gl_Position = view_proj(entry.x) * vec4(view, 1.0);
	v_uv = vertex_inputs(vertex).uv;
	v_id = id;
	v_instance = entry.x;
	v_origin = ivec2(0);
	if (shadow_pass()) {
		// orthographic (w is 1): the entry's window moved to the origin of a
		// window-sized viewport, so the GPU clips what lies outside it
		v_origin = entry_rect(id >> TRIANGLE_BITS).xy;
		vec2 texel = (gl_Position.xy * 0.5 + 0.5) * VSM_TEXELS_XY;
		gl_Position.xy = (texel - vec2(v_origin)) / float(VSM_PAGE_SIZE * RASTER_WINDOW_PAGES) * 2.0 - 1.0;
	}
}

#[fragment]
#version 450

#include "regolith_talus_common.glsli"

layout(location = 0) flat in uint v_id;
layout(location = 1) flat in uint v_instance;
layout(location = 2) flat in ivec2 v_origin;
layout(location = 3) flat in uint v_material;
layout(location = 4) in vec2 v_uv;

void main() {
	if (!mask_covers(materials[v_material], v_uv)) {
		discard;
	}
	write_pixel(v_instance, v_origin + ivec2(gl_FragCoord.xy), gl_FragCoord.z, v_id);
}
