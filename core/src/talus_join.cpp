// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Several meshes in one: Talus draws them with one set of lists and one
// shadow map, each instance starting at its own mesh's roots.

#include "regolith/talus.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace regolith::talus {

namespace {

// What a walk from one node can visit.
struct Reach {
	uint32_t clusters = 0, items = 0;
	std::vector<uint32_t> placements; // into Mesh::placements
	std::vector<bool> *materials = nullptr;
};

void visit_group(const Mesh &p_mesh, const Group &p_group, Reach &r_reach) {
	r_reach.items += 1 + p_group.cluster_count;
	for (uint32_t c = p_group.first_cluster; c < p_group.first_cluster + p_group.cluster_count; ++c) {
		const Cluster &cluster = p_mesh.clusters[c];
		if (cluster.placement != NO_PLACEMENT) {
			r_reach.placements.push_back(cluster.placement);
			continue;
		}
		++r_reach.clusters;
		(*r_reach.materials)[cluster.material] = true;
	}
}

void visit_below(const Mesh &p_mesh, uint32_t p_root, Reach &r_reach) {
	std::vector<uint32_t> stack = { p_root };
	while (!stack.empty()) {
		const Node &node = p_mesh.nodes[stack.back()];
		stack.pop_back();
		++r_reach.items;
		for (uint32_t k = node.first; k < node.first + node.count; ++k) {
			if (node.leaf) {
				visit_group(p_mesh, p_mesh.groups[k], r_reach);
			} else {
				stack.push_back(k);
			}
		}
	}
}

MeshRange range_of(const Mesh &p_mesh) {
	std::vector<bool> used(p_mesh.materials.size(), false);
	Reach whole;
	whole.materials = &used;
	MeshRange range;
	range.root_count = uint32_t(p_mesh.roots.size());
	for (uint32_t root : p_mesh.roots) {
		visit_below(p_mesh, root, whole);
		const Sphere &b = p_mesh.nodes[root].bounds;
		range.radius = std::max(range.radius, std::hypot(b.x, b.y, b.z) + b.r);
	}
	std::vector<Reach> parts(p_mesh.parts.size());
	for (size_t p = 0; p < parts.size(); ++p) {
		parts[p].materials = &used;
		visit_below(p_mesh, p_mesh.parts[p], parts[p]);
	}
	range.clusters = whole.clusters;
	range.items = whole.items;
	range.placed = uint32_t(whole.placements.size());
	for (uint32_t placement : whole.placements) {
		const Reach &part = parts[p_mesh.placements[placement].part];
		range.clusters += part.clusters;
		range.items += part.items;
	}
	for (uint32_t m = 0; m < used.size(); ++m) {
		if (used[m]) {
			range.materials.push_back(m);
		}
	}
	return range;
}

// p_material in r_out's materials: the one there already, if named and the same.
uint32_t shared_material(Mesh &r_out, const Material &p_material, const std::string &p_name) {
	for (uint32_t i = 0; !p_name.empty() && i < r_out.materials.size(); ++i) {
		if (r_out.material_names[i] == p_name && std::memcmp(&r_out.materials[i], &p_material, sizeof(Material)) == 0) {
			return i;
		}
	}
	r_out.materials.push_back(p_material);
	r_out.material_names.push_back(p_name);
	return uint32_t(r_out.materials.size() - 1);
}

} // namespace

JoinedMesh join(std::vector<Mesh> &&p_meshes) {
	Mesh shared; // its materials and their names only
	std::vector<MeshRange> ranges;
	uint32_t roots = 0;
	for (Mesh &m : p_meshes) {
		MeshRange range = range_of(m);
		range.first_root = roots;
		roots += range.root_count;
		std::vector<uint32_t> material_of;
		for (size_t i = 0; i < m.materials.size(); ++i) {
			material_of.push_back(shared_material(shared, m.materials[i], i < m.material_names.size() ? m.material_names[i] : ""));
		}
		for (Cluster &c : m.clusters) {
			c.material = c.material < material_of.size() ? material_of[c.material] : 0;
		}
		for (uint32_t &material : range.materials) {
			material = material_of[material];
		}
		m.materials.clear();
		m.material_names.clear();
		ranges.push_back(std::move(range));
	}
	JoinedMesh out;
	out.mesh = p_meshes.size() == 1 ? std::move(p_meshes[0]) : combine(std::move(p_meshes));
	out.mesh.materials = std::move(shared.materials);
	out.mesh.material_names = std::move(shared.material_names);
	out.ranges = std::move(ranges);
	return out;
}

} // namespace regolith::talus
