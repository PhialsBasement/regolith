// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// talus_bake IN.gltf|IN.glb OUT.rgt: every triangle mesh in the scene,
// placed by its node, merged and built into a Talus hierarchy.

#define CGLTF_IMPLEMENTATION
#include <cgltf.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "regolith/talus.hpp"

namespace {

struct Merged {
	std::vector<float> positions, normals;
	std::vector<uint32_t> indices;
};

// p_m applied to a point (p_w 1) or a direction (p_w 0); glTF matrices are column-major
void transform(const float p_m[16], const float *p_v, float p_w, float *r_out) {
	for (int r = 0; r < 3; ++r) {
		r_out[r] = p_m[r] * p_v[0] + p_m[4 + r] * p_v[1] + p_m[8 + r] * p_v[2] + p_m[12 + r] * p_w;
	}
}

// One primitive's triangles, placed by p_world, appended; false if it has none to give.
bool append_primitive(const cgltf_primitive &p_prim, const float p_world[16], Merged &r_out) {
	if (p_prim.type != cgltf_primitive_type_triangles) {
		return false;
	}
	const cgltf_accessor *pos = nullptr, *nrm = nullptr;
	for (size_t a = 0; a < p_prim.attributes_count; ++a) {
		const cgltf_attribute &attr = p_prim.attributes[a];
		pos = attr.type == cgltf_attribute_type_position ? attr.data : pos;
		nrm = attr.type == cgltf_attribute_type_normal ? attr.data : nrm;
	}
	if (!pos || !nrm || nrm->count != pos->count) {
		return false;
	}
	const uint32_t base = uint32_t(r_out.positions.size() / 3);
	for (size_t v = 0; v < pos->count; ++v) {
		float p[3], n[3], out[3];
		cgltf_accessor_read_float(pos, v, p, 3);
		cgltf_accessor_read_float(nrm, v, n, 3);
		transform(p_world, p, 1.0f, out);
		r_out.positions.insert(r_out.positions.end(), out, out + 3);
		transform(p_world, n, 0.0f, out);
		const float len = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
		const float inv = len > 0.0f ? 1.0f / len : 0.0f;
		r_out.normals.insert(r_out.normals.end(), { out[0] * inv, out[1] * inv, out[2] * inv });
	}
	const size_t count = p_prim.indices ? p_prim.indices->count : pos->count;
	for (size_t i = 0; i + 2 < count; i += 3) {
		for (size_t k = 0; k < 3; ++k) {
			const size_t local = p_prim.indices ? cgltf_accessor_read_index(p_prim.indices, i + k) : i + k;
			r_out.indices.push_back(base + uint32_t(local));
		}
	}
	return true;
}

} // namespace

int main(int argc, char **argv) {
	if (argc != 3) {
		std::fprintf(stderr, "usage: talus_bake IN.gltf|IN.glb OUT.rgt\n");
		return 2;
	}
	cgltf_options options = {};
	cgltf_data *data = nullptr;
	if (cgltf_parse_file(&options, argv[1], &data) != cgltf_result_success ||
			cgltf_load_buffers(&options, data, argv[1]) != cgltf_result_success || cgltf_validate(data) != cgltf_result_success) {
		std::fprintf(stderr, "talus_bake: can't read %s as glTF\n", argv[1]);
		cgltf_free(data);
		return 1;
	}
	Merged merged;
	size_t skipped = 0;
	for (size_t n = 0; n < data->nodes_count; ++n) {
		const cgltf_node &node = data->nodes[n];
		if (!node.mesh) {
			continue;
		}
		float world[16];
		cgltf_node_transform_world(&node, world);
		for (size_t p = 0; p < node.mesh->primitives_count; ++p) {
			skipped += append_primitive(node.mesh->primitives[p], world, merged) ? 0 : 1;
		}
	}
	cgltf_free(data);
	if (skipped > 0) {
		std::fprintf(stderr, "talus_bake: skipped %zu primitives without triangles, positions and normals\n", skipped);
	}
	const auto start = std::chrono::steady_clock::now();
	std::string error;
	const regolith::talus::Mesh mesh = regolith::talus::build(merged.positions, merged.normals, merged.indices, error);
	if (!error.empty() || !regolith::talus::save(mesh, argv[2], error)) {
		std::fprintf(stderr, "talus_bake: %s\n", error.c_str());
		return 1;
	}
	uint32_t levels = 0;
	for (const regolith::talus::Cluster &c : mesh.clusters) {
		levels = std::max(levels, c.level + 1);
	}
	const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	std::printf("%zu triangles, %zu vertices -> %zu clusters in %u levels, %.1f s\n", merged.indices.size() / 3,
			mesh.vertex_count(), mesh.clusters.size(), levels, seconds);
	return 0;
}
