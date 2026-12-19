// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_hierarchy.hpp"

#include <algorithm>
#include <utility>

#include <meshoptimizer.h>

namespace regolith::talus {

Sphere enclosing(const std::vector<Sphere> &p_spheres) {
	const meshopt_Bounds b = meshopt_computeSphereBounds(&p_spheres[0].x, p_spheres.size(), sizeof(Sphere), &p_spheres[0].r, sizeof(Sphere));
	return { b.center[0], b.center[1], b.center[2], b.radius };
}

namespace {

// A group before its clusters are reordered.
Group describe(const Mesh &p_mesh, const std::vector<uint32_t> &p_members) {
	std::vector<Sphere> bounds;
	for (uint32_t c : p_members) {
		bounds.push_back(p_mesh.clusters[c].bounds);
	}
	Group g;
	g.bounds = enclosing(bounds);
	const Cluster &first = p_mesh.clusters[p_members[0]];
	g.parent_error = first.parent_error;
	// a root group's parent sphere is unused: its own bounds stand in
	g.lod_bounds = first.parent_error == ROOT_PARENT_ERROR ? g.bounds : first.parent_lod_bounds;
	g.cluster_count = uint32_t(p_members.size());
	return g;
}

class HierarchyBuilder {
public:
	HierarchyBuilder(const std::vector<Group> &p_groups) :
			groups_(p_groups) {}

	// The nodes, and the groups in the order the leaves hold them.
	void run(std::vector<Node> &r_nodes, std::vector<uint32_t> &r_order) {
		std::vector<uint32_t> all(groups_.size());
		for (uint32_t i = 0; i < all.size(); ++i) {
			all[i] = i;
		}
		nodes_.emplace_back();
		build(0, all);
		r_nodes = std::move(nodes_);
		r_order = std::move(order_);
	}

private:
	void build(uint32_t p_node, std::vector<uint32_t> &p_items) {
		describe_node(nodes_[p_node], p_items);
		if (p_items.size() <= LEAF_GROUPS) {
			nodes_[p_node].leaf = 1;
			nodes_[p_node].first = uint32_t(order_.size());
			nodes_[p_node].count = uint32_t(p_items.size());
			order_.insert(order_.end(), p_items.begin(), p_items.end());
			return;
		}
		sort_along_longest_axis(p_items);
		const size_t chunk = (p_items.size() + NODE_CHILDREN - 1) / NODE_CHILDREN;
		const uint32_t children = uint32_t((p_items.size() + chunk - 1) / chunk);
		// the children sit together, their own children after them
		const uint32_t first = uint32_t(nodes_.size());
		nodes_[p_node].first = first;
		nodes_[p_node].count = children;
		nodes_.resize(nodes_.size() + children);
		for (uint32_t k = 0; k < children; ++k) {
			const size_t lo = k * chunk, hi = std::min(p_items.size(), lo + chunk);
			std::vector<uint32_t> part(p_items.begin() + lo, p_items.begin() + hi);
			build(first + k, part);
		}
	}

	// Around every group below: each group's spheres are enclosed directly,
	// so a node's test never fails where one of its groups' would pass.
	void describe_node(Node &r_node, const std::vector<uint32_t> &p_items) const {
		std::vector<Sphere> bounds, lods;
		r_node.max_parent_error = 0.0f;
		for (uint32_t g : p_items) {
			bounds.push_back(groups_[g].bounds);
			lods.push_back(groups_[g].lod_bounds);
			r_node.max_parent_error = std::max(r_node.max_parent_error, groups_[g].parent_error);
		}
		r_node.bounds = enclosing(bounds);
		r_node.lod_bounds = enclosing(lods);
	}

	void sort_along_longest_axis(std::vector<uint32_t> &r_items) const {
		float lo[3] = { 3e38f, 3e38f, 3e38f }, hi[3] = { -3e38f, -3e38f, -3e38f };
		for (uint32_t g : r_items) {
			const float c[3] = { groups_[g].bounds.x, groups_[g].bounds.y, groups_[g].bounds.z };
			for (int a = 0; a < 3; ++a) {
				lo[a] = std::min(lo[a], c[a]);
				hi[a] = std::max(hi[a], c[a]);
			}
		}
		int axis = 0;
		for (int a = 1; a < 3; ++a) {
			axis = hi[a] - lo[a] > hi[axis] - lo[axis] ? a : axis;
		}
		const auto centre = [&](uint32_t p_g) {
			const Sphere &s = groups_[p_g].bounds;
			return axis == 0 ? s.x : (axis == 1 ? s.y : s.z);
		};
		std::sort(r_items.begin(), r_items.end(), [&](uint32_t p_a, uint32_t p_b) { return centre(p_a) < centre(p_b); });
	}

	const std::vector<Group> &groups_;
	std::vector<Node> nodes_;
	std::vector<uint32_t> order_;
};

} // namespace

void build_hierarchy(Mesh &r_mesh, const std::vector<std::vector<uint32_t>> &p_members) {
	std::vector<Group> groups;
	for (const std::vector<uint32_t> &members : p_members) {
		groups.push_back(describe(r_mesh, members));
	}
	std::vector<uint32_t> order;
	HierarchyBuilder(groups).run(r_mesh.nodes, order);
	std::vector<Cluster> clusters;
	clusters.reserve(r_mesh.clusters.size());
	r_mesh.groups.clear();
	for (uint32_t g : order) {
		Group group = groups[g];
		group.first_cluster = uint32_t(clusters.size());
		for (uint32_t c : p_members[g]) {
			clusters.push_back(r_mesh.clusters[c]);
		}
		r_mesh.groups.push_back(group);
	}
	r_mesh.clusters = std::move(clusters);
}

namespace {

// Levels of nodes from p_root down to its deepest leaf.
uint32_t depth_below(const Mesh &p_mesh, uint32_t p_root) {
	uint32_t deepest = 0;
	std::vector<std::pair<uint32_t, uint32_t>> stack = { { p_root, 1 } };
	while (!stack.empty()) {
		const auto [node, depth] = stack.back();
		stack.pop_back();
		deepest = std::max(deepest, depth);
		const Node &n = p_mesh.nodes[node];
		for (uint32_t k = 0; !n.leaf && k < n.count; ++k) {
			stack.push_back({ n.first + k, depth + 1 });
		}
	}
	return deepest;
}

} // namespace

uint32_t Mesh::walk_levels() const {
	uint32_t roots_depth = 0, parts_depth = 0;
	for (uint32_t r : roots) {
		roots_depth = std::max(roots_depth, depth_below(*this, r));
	}
	for (uint32_t p : parts) {
		parts_depth = std::max(parts_depth, depth_below(*this, p));
	}
	return roots_depth + parts_depth;
}

} // namespace regolith::talus
