#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// A view's instances from the node's: each node instance (relative to the
// node) mapped by the node-to-view transform, once per clipmap level in a
// shadow pass (the camera's view has one). The walk places its own after
// these.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

struct Instance {
	vec4 rows[3];
	vec4 scale; // largest axis scale, clipmap level and mesh, root instance (uint bits), the root's largest axis scale
};

// the node's instances: the rows of a 3x4 relative to the node
layout(set = 0, binding = 0, std430) restrict readonly buffer NodeInstances { vec4 node_instances[]; };
layout(set = 0, binding = 1, std430) restrict writeonly buffer ViewInstances { Instance view_instances[]; };
// which mesh each node instance is, and those (regolith_talus_common.glsli's Meshes)
layout(set = 0, binding = 2, std430) restrict readonly buffer Kinds { uint kinds[]; };
layout(set = 0, binding = 3, std430) restrict readonly buffer Meshes { uvec4 meshes[]; };
const uint LEVEL_BITS = 8u;

layout(push_constant, std430) uniform Push {
	vec4 to_view[3]; // node to view: the rows of a 3x4
	uint count; // node instances
	uint levels; // copies, one per clipmap level
	float view_scale; // largest axis scale of to_view
	// an instance whose origin is this near the camera (view units; at the
	// view's origin) runs its materials' vertex(), in the first wind_levels copies
	float wind_distance;
	uint wind_levels;
	uint pad[3];
} p;

// the root index's top bit: set when its materials' vertex() runs within the wind distance
const uint ROOT_WIND = 0x80000000u;

void main() {
	uint i = gl_GlobalInvocationID.x;
	if (i >= p.count * p.levels) {
		return;
	}
	uint node = i % p.count;
	mat3 node_linear = mat3(node_instances[3 * node].xyz, node_instances[3 * node + 1].xyz, node_instances[3 * node + 2].xyz);
	vec3 node_origin = vec3(node_instances[3 * node].w, node_instances[3 * node + 1].w, node_instances[3 * node + 2].w);
	Instance out_instance;
	for (int r = 0; r < 3; r++) {
		// row r of to_view times the instance's 3x4 (node_linear holds rows as columns)
		vec3 row = p.to_view[r].xyz;
		vec3 linear = row * transpose(node_linear);
		out_instance.rows[r] = vec4(linear, dot(row, node_origin) + p.to_view[r].w);
	}
	// the instance's largest axis scale, times the view's
	vec3 axes = vec3(length(transpose(node_linear)[0]), length(transpose(node_linear)[1]), length(transpose(node_linear)[2]));
	// each is its own root
	float scale = max(max(axes.x, axes.y), axes.z) * p.view_scale;
	uint level = i / p.count;
	vec3 origin = vec3(out_instance.rows[0].w, out_instance.rows[1].w, out_instance.rows[2].w);
	// a mesh whose materials move nothing stays at rest: its shadow is kept
	bool wind = meshes[kinds[node]].w != 0u && level < p.wind_levels && length(origin) < p.wind_distance;
	out_instance.scale = vec4(scale, uintBitsToFloat(level | (kinds[node] << LEVEL_BITS)), uintBitsToFloat(i | (wind ? ROOT_WIND : 0u)), scale);
	view_instances[i] = out_instance;
}
