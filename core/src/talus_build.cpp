// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/talus.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include <meshoptimizer.h>

namespace regolith::talus {

namespace {

// clusters per group: each group of 8 is simplified to half its
// triangles and re-split into about 4
constexpr size_t GROUP_SIZE = 8;
// a group that can't shed more than this share of its triangles stays as it is
constexpr double MAX_KEPT_SHARE = 0.85;
// more levels than a 32-bit triangle count can halve through
constexpr uint32_t MAX_LEVELS = 40;
// a group's own clusters, roots and everything else get distinct ids
constexpr int32_t NO_GROUP = -1;

Sphere sphere_of(const meshopt_Bounds &p_b) {
	return { p_b.center[0], p_b.center[1], p_b.center[2], p_b.radius };
}

Sphere enclosing(const std::vector<Sphere> &p_spheres) {
	return sphere_of(meshopt_computeSphereBounds(&p_spheres[0].x, p_spheres.size(), sizeof(Sphere), &p_spheres[0].r, sizeof(Sphere)));
}

class Builder {
public:
	Builder(const std::vector<float> &p_positions, const std::vector<float> &p_normals) {
		mesh_.positions = p_positions;
		mesh_.normals = p_normals;
		// vertices that share a position but not a normal still share an edge
		position_id_.resize(mesh_.vertex_count());
		meshopt_generatePositionRemap(position_id_.data(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float));
	}

	Mesh run(const std::vector<uint32_t> &p_indices) {
		std::vector<uint32_t> working = add_clusters(p_indices, nullptr, 0.0f, 0);
		std::vector<uint32_t> roots;
		for (uint32_t level = 0; working.size() > 1 && level < MAX_LEVELS; ++level) {
			working = simplify_level(working, roots, level + 1);
		}
		return std::move(mesh_);
	}

private:
	// Splits p_indices into clusters at p_level. They share p_lod_bounds and
	// p_lod_error, or (null bounds: full detail) take their own bounds and 0.
	std::vector<uint32_t> add_clusters(const std::vector<uint32_t> &p_indices, const Sphere *p_lod_bounds, float p_lod_error, uint32_t p_level) {
		const size_t max_count = meshopt_buildMeshletsBound(p_indices.size(), MAX_CLUSTER_VERTICES, MAX_CLUSTER_TRIANGLES);
		std::vector<meshopt_Meshlet> meshlets(max_count);
		std::vector<uint32_t> local_vertices(p_indices.size());
		std::vector<uint8_t> local_triangles(p_indices.size());
		meshlets.resize(meshopt_buildMeshlets(meshlets.data(), local_vertices.data(), local_triangles.data(), p_indices.data(),
				p_indices.size(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float), MAX_CLUSTER_VERTICES,
				MAX_CLUSTER_TRIANGLES, 0.0f));
		std::vector<uint32_t> ids;
		for (const meshopt_Meshlet &m : meshlets) {
			ids.push_back(add_cluster(m, local_vertices, local_triangles, p_lod_bounds, p_lod_error, p_level));
		}
		return ids;
	}

	uint32_t add_cluster(const meshopt_Meshlet &p_m, const std::vector<uint32_t> &p_local_vertices,
			const std::vector<uint8_t> &p_local_triangles, const Sphere *p_lod_bounds, float p_lod_error, uint32_t p_level) {
		Cluster c;
		c.vertex_offset = uint32_t(mesh_.cluster_vertices.size());
		c.vertex_count = p_m.vertex_count;
		c.triangle_offset = uint32_t(mesh_.triangles.size());
		c.triangle_count = p_m.triangle_count;
		c.level = p_level;
		const uint32_t *verts = &p_local_vertices[p_m.vertex_offset];
		mesh_.cluster_vertices.insert(mesh_.cluster_vertices.end(), verts, verts + p_m.vertex_count);
		std::vector<uint32_t> global;
		for (uint32_t t = 0; t < p_m.triangle_count; ++t) {
			const uint8_t *tri = &p_local_triangles[p_m.triangle_offset + 3 * t];
			mesh_.triangles.push_back(uint32_t(tri[0]) | uint32_t(tri[1]) << 8 | uint32_t(tri[2]) << 16);
			global.insert(global.end(), { verts[tri[0]], verts[tri[1]], verts[tri[2]] });
		}
		c.bounds = sphere_of(meshopt_computeClusterBounds(global.data(), global.size(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float)));
		c.lod_bounds = p_lod_bounds ? *p_lod_bounds : c.bounds;
		c.lod_error = p_lod_error;
		mesh_.clusters.push_back(c);
		indices_.push_back(std::move(global));
		return uint32_t(mesh_.clusters.size() - 1);
	}

	// One level up: p_working grouped, each group simplified to half and
	// re-split. Groups that won't simplify join r_roots. The new clusters.
	std::vector<uint32_t> simplify_level(const std::vector<uint32_t> &p_working, std::vector<uint32_t> &r_roots, uint32_t p_level) {
		const std::vector<std::vector<uint32_t>> groups = partition(p_working);
		const std::vector<uint8_t> locks = shared_vertices(groups, r_roots);
		std::vector<uint32_t> next;
		for (const std::vector<uint32_t> &group : groups) {
			std::vector<uint32_t> made = simplify_group(group, locks, p_level);
			if (made.empty()) {
				r_roots.insert(r_roots.end(), group.begin(), group.end());
				continue;
			}
			next.insert(next.end(), made.begin(), made.end());
			// replaced by coarser clusters: never grouped or locked against again
			for (uint32_t id : group) {
				indices_[id] = {};
			}
		}
		return next;
	}

	std::vector<std::vector<uint32_t>> partition(const std::vector<uint32_t> &p_clusters) const {
		std::vector<uint32_t> flat, counts;
		for (uint32_t id : p_clusters) {
			flat.insert(flat.end(), indices_[id].begin(), indices_[id].end());
			counts.push_back(uint32_t(indices_[id].size()));
		}
		std::vector<uint32_t> part(p_clusters.size());
		const size_t n = meshopt_partitionClusters(part.data(), flat.data(), flat.size(), counts.data(), counts.size(),
				mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float), GROUP_SIZE);
		std::vector<std::vector<uint32_t>> groups(n);
		for (size_t i = 0; i < p_clusters.size(); ++i) {
			groups[part[i]].push_back(p_clusters[i]);
		}
		return groups;
	}

	// meshopt lock flags per vertex: on a position used by more than one
	// group, or by a group and a root, so neighbours keep their shared edges
	std::vector<uint8_t> shared_vertices(const std::vector<std::vector<uint32_t>> &p_groups, const std::vector<uint32_t> &p_roots) const {
		std::vector<int32_t> owner(position_id_.size(), NO_GROUP);
		std::vector<uint8_t> shared(position_id_.size(), 0);
		const auto claim = [&](uint32_t p_cluster, int32_t p_group) {
			for (uint32_t v : indices_[p_cluster]) {
				const uint32_t pid = position_id_[v];
				if (owner[pid] == NO_GROUP) {
					owner[pid] = p_group;
				} else if (owner[pid] != p_group) {
					shared[pid] = 1;
				}
			}
		};
		for (size_t g = 0; g < p_groups.size(); ++g) {
			for (uint32_t id : p_groups[g]) {
				claim(id, int32_t(g));
			}
		}
		for (uint32_t id : p_roots) {
			claim(id, int32_t(p_groups.size())); // all roots: one group nobody else is in
		}
		std::vector<uint8_t> locks(position_id_.size());
		for (size_t v = 0; v < locks.size(); ++v) {
			locks[v] = shared[position_id_[v]] ? meshopt_SimplifyVertex_Lock : 0;
		}
		return locks;
	}

	// The group's clusters merged, halved and re-split; empty if it won't halve.
	std::vector<uint32_t> simplify_group(const std::vector<uint32_t> &p_group, const std::vector<uint8_t> &p_locks, uint32_t p_level) {
		std::vector<uint32_t> merged;
		std::vector<Sphere> child_lods;
		float error = 0.0f;
		for (uint32_t id : p_group) {
			merged.insert(merged.end(), indices_[id].begin(), indices_[id].end());
			child_lods.push_back(mesh_.clusters[id].lod_bounds);
			error = std::max(error, mesh_.clusters[id].lod_error);
		}
		std::vector<uint32_t> simplified(merged.size());
		const size_t target = merged.size() / 6 * 3;
		float simplify_error = 0.0f;
		simplified.resize(meshopt_simplifyWithAttributes(simplified.data(), merged.data(), merged.size(), mesh_.positions.data(),
				mesh_.vertex_count(), 3 * sizeof(float), nullptr, 0, nullptr, 0, p_locks.data(), target, FLT_MAX,
				meshopt_SimplifyErrorAbsolute | meshopt_SimplifySparse, &simplify_error));
		if (simplified.empty() || double(simplified.size()) > MAX_KEPT_SHARE * double(merged.size())) {
			return {};
		}
		// monotonic: never finer than the children, never inside them
		error = std::max(error, simplify_error);
		const Sphere lod = enclosing(child_lods);
		for (uint32_t id : p_group) {
			mesh_.clusters[id].parent_lod_bounds = lod;
			mesh_.clusters[id].parent_error = error;
		}
		return add_clusters(simplified, &lod, error, p_level);
	}

	Mesh mesh_;
	std::vector<uint32_t> position_id_;
	// each cluster's triangles as mesh vertex indices, while it can still be grouped
	std::vector<std::vector<uint32_t>> indices_;
};

bool all_finite(const std::vector<float> &p_values) {
	return std::all_of(p_values.begin(), p_values.end(), [](float p_x) { return std::isfinite(p_x); });
}

} // namespace

Mesh build(const std::vector<float> &p_positions, const std::vector<float> &p_normals,
		const std::vector<uint32_t> &p_indices, std::string &r_error) {
	const size_t vertex_count = p_positions.size() / 3;
	if (p_positions.size() % 3 != 0 || p_normals.size() != p_positions.size() || p_indices.size() % 3 != 0) {
		r_error = "positions and normals need xyz per vertex, indices three per triangle";
		return {};
	}
	if (p_indices.empty() || vertex_count >= UINT32_MAX) {
		r_error = "no triangles, or too many vertices";
		return {};
	}
	if (!all_finite(p_positions) || !all_finite(p_normals)) {
		r_error = "a position or normal is not finite";
		return {};
	}
	if (*std::max_element(p_indices.begin(), p_indices.end()) >= vertex_count) {
		r_error = "an index points past the last vertex";
		return {};
	}
	return Builder(p_positions, p_normals).run(p_indices);
}

} // namespace regolith::talus
