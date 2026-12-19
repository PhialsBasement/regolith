// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// talus_bake IN.gltf|IN.glb OUT.rgt: every triangle mesh in the scene,
// placed by its node, built into Talus hierarchies: one per material over
// the plain meshes, and one per material over the meshes drawn at many
// places (EXT_mesh_gpu_instancing), merging them at coarse levels.

#define CGLTF_IMPLEMENTATION
#include <cgltf.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "regolith/talus.hpp"

using regolith::talus::Geometry;
using regolith::talus::Placement;

namespace {

// a mesh placed many times, and where
struct Placed {
	std::vector<Geometry> parts;
	std::vector<Placement> placements;
};

struct Scene {
	std::map<uint32_t, Geometry> plain; // by material
	std::map<uint32_t, Placed> placed; // by material
	std::vector<regolith::talus::Material> materials;
	size_t skipped = 0;
};

// p_m applied to a point (p_w 1) or a direction (p_w 0); glTF matrices are column-major
void transform(const float p_m[16], const float *p_v, float p_w, float *r_out) {
	for (int r = 0; r < 3; ++r) {
		r_out[r] = p_m[r] * p_v[0] + p_m[4 + r] * p_v[1] + p_m[8 + r] * p_v[2] + p_m[12 + r] * p_w;
	}
}

void multiply(const float p_a[16], const float p_b[16], float r_out[16]) {
	for (int c = 0; c < 4; ++c) {
		for (int r = 0; r < 4; ++r) {
			r_out[4 * c + r] = p_a[r] * p_b[4 * c] + p_a[4 + r] * p_b[4 * c + 1] + p_a[8 + r] * p_b[4 * c + 2] + p_a[12 + r] * p_b[4 * c + 3];
		}
	}
}

// One primitive's triangles appended to r_out, placed by p_world; false if it has none to give.
bool append_primitive(const cgltf_primitive &p_prim, const float p_world[16], Geometry &r_out) {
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

// The node's instances as column-major matrices: its own transform times each TRS.
std::vector<std::array<float, 16>> instance_matrices(const cgltf_node &p_node, const float p_world[16]) {
	const cgltf_accessor *t = nullptr, *r = nullptr, *s = nullptr;
	for (size_t a = 0; a < p_node.mesh_gpu_instancing.attributes_count; ++a) {
		const cgltf_attribute &attr = p_node.mesh_gpu_instancing.attributes[a];
		const std::string name = attr.name;
		t = name == "TRANSLATION" ? attr.data : t;
		r = name == "ROTATION" ? attr.data : r;
		s = name == "SCALE" ? attr.data : s;
	}
	const size_t count = t ? t->count : (r ? r->count : (s ? s->count : 0));
	std::vector<std::array<float, 16>> out;
	for (size_t i = 0; i < count; ++i) {
		float tr[3] = { 0, 0, 0 }, q[4] = { 0, 0, 0, 1 }, sc[3] = { 1, 1, 1 };
		if (t) cgltf_accessor_read_float(t, i, tr, 3);
		if (r) cgltf_accessor_read_float(r, i, q, 4);
		if (s) cgltf_accessor_read_float(s, i, sc, 3);
		const float x = q[0], y = q[1], z = q[2], w = q[3];
		// column-major rotation from the quaternion, columns scaled
		const float local[16] = { (1 - 2 * (y * y + z * z)) * sc[0], 2 * (x * y + z * w) * sc[0], 2 * (x * z - y * w) * sc[0], 0,
			2 * (x * y - z * w) * sc[1], (1 - 2 * (x * x + z * z)) * sc[1], 2 * (y * z + x * w) * sc[1], 0,
			2 * (x * z + y * w) * sc[2], 2 * (y * z - x * w) * sc[2], (1 - 2 * (x * x + y * y)) * sc[2], 0, tr[0], tr[1], tr[2], 1 };
		std::array<float, 16> m;
		multiply(p_world, local, m.data());
		out.push_back(m);
	}
	return out;
}

Placement placement_of(const std::array<float, 16> &p_m, uint32_t p_part) {
	Placement p;
	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 4; ++c) {
			p.rows[4 * r + c] = p_m[4 * c + r];
		}
	}
	float scale = 0.0f;
	for (int c = 0; c < 3; ++c) {
		scale = std::max(scale, std::sqrt(p_m[4 * c] * p_m[4 * c] + p_m[4 * c + 1] * p_m[4 * c + 1] + p_m[4 * c + 2] * p_m[4 * c + 2]));
	}
	p.scale = scale;
	p.part = p_part;
	return p;
}

// The glTF materials; those named in p_voxelized may turn to voxels at
// coarse levels (shape preserving). False, with the
// name in r_missing, if a named material isn't there.
bool read_materials(const cgltf_data &p_data, const std::set<std::string> &p_voxelized, Scene &r_scene, std::string &r_missing) {
	std::set<std::string> found;
	for (size_t i = 0; i < p_data.materials_count; ++i) {
		regolith::talus::Material m;
		const cgltf_material &src = p_data.materials[i];
		const std::string name = src.name ? src.name : "";
		if (p_voxelized.count(name)) {
			m.voxelize = 1;
			found.insert(name);
		}
		if (src.has_pbr_metallic_roughness) {
			std::copy(src.pbr_metallic_roughness.base_color_factor, src.pbr_metallic_roughness.base_color_factor + 4, m.albedo);
		}
		m.double_sided = src.double_sided ? 1 : 0;
		r_scene.materials.push_back(m);
	}
	r_scene.materials.emplace_back(); // for primitives without a material
	for (const std::string &name : p_voxelized) {
		if (!found.count(name)) {
			r_missing = name;
			return false;
		}
	}
	return true;
}

void read_node(const cgltf_data &p_data, const cgltf_node &p_node, Scene &r_scene) {
	float world[16];
	cgltf_node_transform_world(&p_node, world);
	const float identity[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	for (size_t p = 0; p < p_node.mesh->primitives_count; ++p) {
		const cgltf_primitive &prim = p_node.mesh->primitives[p];
		const uint32_t material = prim.material ? uint32_t(cgltf_material_index(&p_data, prim.material)) : uint32_t(p_data.materials_count);
		if (!p_node.has_mesh_gpu_instancing) {
			Geometry &g = r_scene.plain[material];
			g.material = material;
			g.voxelize = r_scene.materials[material].voxelize != 0;
			r_scene.skipped += append_primitive(prim, world, g) ? 0 : 1;
			continue;
		}
		Placed &placed = r_scene.placed[material];
		Geometry part;
		part.material = material;
		part.voxelize = r_scene.materials[material].voxelize != 0;
		if (!append_primitive(prim, identity, part)) {
			++r_scene.skipped;
			continue;
		}
		const uint32_t index = uint32_t(placed.parts.size());
		placed.parts.push_back(std::move(part));
		for (const std::array<float, 16> &m : instance_matrices(p_node, world)) {
			placed.placements.push_back(placement_of(m, index));
		}
	}
}

} // namespace

int main(int argc, char **argv) {
	if (argc < 3) {
		std::fprintf(stderr, "usage: talus_bake IN.gltf|IN.glb OUT.rgt [VOXELIZED_MATERIAL...]\n");
		return 2;
	}
	const std::set<std::string> voxelized(argv + 3, argv + argc);
	cgltf_options options = {};
	cgltf_data *data = nullptr;
	if (cgltf_parse_file(&options, argv[1], &data) != cgltf_result_success ||
			cgltf_load_buffers(&options, data, argv[1]) != cgltf_result_success || cgltf_validate(data) != cgltf_result_success) {
		std::fprintf(stderr, "talus_bake: can't read %s as glTF\n", argv[1]);
		cgltf_free(data);
		return 1;
	}
	Scene scene;
	std::string missing;
	if (!read_materials(*data, voxelized, scene, missing)) {
		std::fprintf(stderr, "talus_bake: no material named %s\n", missing.c_str());
		cgltf_free(data);
		return 1;
	}
	for (size_t n = 0; n < data->nodes_count; ++n) {
		if (data->nodes[n].mesh) {
			read_node(*data, data->nodes[n], scene);
		}
	}
	cgltf_free(data);
	if (scene.skipped > 0) {
		std::fprintf(stderr, "talus_bake: skipped %zu primitives without triangles, positions and normals\n", scene.skipped);
	}
	const auto start = std::chrono::steady_clock::now();
	std::string error;
	std::vector<regolith::talus::Mesh> meshes;
	for (auto &[material, geometry] : scene.plain) {
		std::printf("material %u: %zu triangles\n", material, geometry.indices.size() / 3);
		meshes.push_back(regolith::talus::build(geometry, error));
		if (!error.empty()) {
			break;
		}
	}
	for (auto &[material, placed] : scene.placed) {
		if (!error.empty()) {
			break;
		}
		std::printf("material %u: %zu parts at %zu places\n", material, placed.parts.size(), placed.placements.size());
		meshes.push_back(regolith::talus::build_placed(placed.parts, placed.placements, error));
	}
	if (!error.empty()) {
		std::fprintf(stderr, "talus_bake: %s\n", error.c_str());
		return 1;
	}
	regolith::talus::Mesh mesh = regolith::talus::combine(std::move(meshes));
	mesh.materials = scene.materials;
	if (!regolith::talus::save(mesh, argv[2], error)) {
		std::fprintf(stderr, "talus_bake: %s\n", error.c_str());
		return 1;
	}
	const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	std::printf("%zu clusters, %zu groups, %zu nodes, %u levels to walk, %zu vertices; %.1f s\n", mesh.clusters.size(),
			mesh.groups.size(), mesh.nodes.size(), mesh.walk_levels(), mesh.vertex_count(), seconds);
	return 0;
}
