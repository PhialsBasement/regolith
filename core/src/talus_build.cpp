// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The cluster hierarchy: clusters grouped level by level, each group made
// coarser as triangles, or, for voxelized materials, as voxels wherever
// those come out closer, until one cluster is left.

#include "regolith/talus.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cfloat>
#include <cmath>
#include <map>
#include <numeric>
#include <unordered_map>

#include <meshoptimizer.h>

#include "regolith/parallel_rows.hpp"
#include "talus_hierarchy.hpp"
#include "talus_raytrace.hpp"
#include "talus_voxel.hpp"

namespace regolith::talus {

namespace {

// clusters per triangle group: each is simplified to half its triangles
constexpr size_t GROUP_SIZE = 8;
// more levels than a 32-bit triangle count can halve through
constexpr uint32_t MAX_LEVELS = 40;
constexpr int32_t NO_GROUP = -1;
// voxel groups (GroupVoxelClusters): merged by Morton order until each
// holds MIN_VOXEL_GROUP, never past MAX_VOXEL_GROUP; searching this far
constexpr size_t MIN_VOXEL_GROUP = 8;
constexpr size_t MAX_VOXEL_GROUP = 32;
constexpr int VOXEL_MERGE_RADIUS = 16;
// a level of at most this many clusters is one group (ClusterDAG's MaxGroupSize)
constexpr size_t MAX_GROUP = 32;
// A lone voxel root may be made coarser while it has more bricks than
// each of these, into clusters of at most that many: one level per
// extra voxel level allowed (two at the top, none in assembly parts).
constexpr uint32_t EXTRA_VOXEL_ROOT_SIZES[] = { 64, 32 };
constexpr uint32_t TOP_EXTRA_VOXEL_LEVELS = 2;
constexpr uint32_t PART_EXTRA_VOXEL_LEVELS = 0;
// ReduceGroup: the first voxel size from the group's area, then grown
// until the voxels fit; at most this many tries
constexpr float VOXEL_SIZE_FACTOR = 0.75f;
constexpr float VOXEL_GROWTH = 1.1f;
constexpr int MAX_VOXEL_TRIES = 200;
// Morton keys over the group bounds: 10 bits per axis
constexpr float MORTON_SCALE = 1023.0f;
// what simplification keeps besides shape: the normal, the UV (textures)
// and the colour (materials read it, a wind its flex and phase)
constexpr size_t SIMPLIFY_ATTRIBUTES = 9;
// attribute weights for simplification, with positions scaled so a triangle
// is about this wide; UVs are weighted by their density
constexpr double TRIANGLE_SIZE = 0.25;
constexpr double NORMAL_WEIGHT = 1.0;
constexpr double COLOR_WEIGHT = 0.0625;
constexpr double UV_DENSITY = 128.0; // a UV weight is 1 / (this * the triangles' UV size)
constexpr double UVS_ARE_SAME = 1.0 / 1024.0; // a UV area under this is zero
constexpr double POINTS_ARE_SAME = 1e-5; // m: a group no larger is a point

Sphere sphere_of(const meshopt_Bounds &p_b) {
	return { p_b.center[0], p_b.center[1], p_b.center[2], p_b.radius };
}

double triangle_area(const std::vector<float> &p_positions, const uint32_t *p_tri) {
	const float *a = &p_positions[3 * p_tri[0]], *b = &p_positions[3 * p_tri[1]], *c = &p_positions[3 * p_tri[2]];
	const double u[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] }, v[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
	return 0.5 * std::hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]);
}

uint32_t spread_bits(uint32_t p_x) {
	p_x &= 0x3ffu;
	p_x = (p_x | (p_x << 16)) & 0x030000ffu;
	p_x = (p_x | (p_x << 8)) & 0x0300f00fu;
	p_x = (p_x | (p_x << 4)) & 0x030c30c3u;
	return (p_x | (p_x << 2)) & 0x09249249u;
}

// p_m's 3x4 applied to a point (p_w 1) or a direction (p_w 0)
void transform(const float p_m[12], const float *p_v, float p_w, float *r_out) {
	for (int r = 0; r < 3; ++r) {
		r_out[r] = p_m[4 * r] * p_v[0] + p_m[4 * r + 1] * p_v[1] + p_m[4 * r + 2] * p_v[2] + p_m[4 * r + 3] * p_w;
	}
}

Sphere transform(const float p_m[12], float p_scale, const Sphere &p_s) {
	float c[3];
	transform(p_m, &p_s.x, 1.0f, c);
	return { c[0], c[1], c[2], p_s.r * p_scale };
}

// What the builder knows of a cluster while it can still be grouped.
struct Child {
	std::vector<uint32_t> indices; // its triangles, as mesh vertex indices
	std::vector<std::array<float, 6>> boxes; // its voxels and those dropped before it
	double area = 0.0; // of its triangles: voxels count none
	uint32_t vertices = 0; // a voxel counts as one
	uint32_t elements = 0; // triangles or bricks
	int32_t generating_group = NO_GROUP;
	bool voxel = false;
};

// A group made coarser: as triangles or as voxels, or not at all.
struct Reduced {
	bool made = false;
	bool voxels = false;
	float error = 0.0f;
	Sphere lod;
	std::vector<uint32_t> simplified;
	VoxelResult voxel_result;
	float voxel_size = 0.0f;
};

// per vertex, what simplification keeps: normal, UV and colour
std::vector<float> simplify_attributes(const Mesh &p_mesh) {
	std::vector<float> out;
	out.reserve(p_mesh.vertex_count() * SIMPLIFY_ATTRIBUTES);
	for (size_t v = 0; v < p_mesh.vertex_count(); ++v) {
		const VertexAttributes &a = p_mesh.attributes[v];
		out.insert(out.end(), { p_mesh.normals[3 * v], p_mesh.normals[3 * v + 1], p_mesh.normals[3 * v + 2], a.uv[0], a.uv[1], a.color[0],
									  a.color[1], a.color[2], a.color[3] });
	}
	return out;
}

// Attribute weights for a group's triangles p_indices. Positions are scaled
// so a triangle is TRIANGLE_SIZE wide; meshopt scales the group (its
// vertices, simplifying sparse) to a unit cube: each weight is rescaled so
// an attribute unit costs the same position error.
std::array<float, SIMPLIFY_ATTRIBUTES> simplify_weights(const Mesh &p_mesh, const std::vector<uint32_t> &p_indices) {
	double area = 0.0, uv_area = 0.0;
	double lo[3] = { DBL_MAX, DBL_MAX, DBL_MAX }, hi[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
	for (size_t t = 0; t + 2 < p_indices.size(); t += 3) {
		area += triangle_area(p_mesh.positions, &p_indices[t]);
		const float *a = p_mesh.attributes[p_indices[t]].uv, *b = p_mesh.attributes[p_indices[t + 1]].uv, *c = p_mesh.attributes[p_indices[t + 2]].uv;
		uv_area += 0.5 * std::fabs(double(b[0] - a[0]) * (c[1] - a[1]) - double(b[1] - a[1]) * (c[0] - a[0]));
	}
	for (uint32_t v : p_indices) {
		for (int k = 0; k < 3; ++k) {
			lo[k] = std::min(lo[k], double(p_mesh.positions[3 * v + k]));
			hi[k] = std::max(hi[k], double(p_mesh.positions[3 * v + k]));
		}
	}
	const double triangles = double(std::max<size_t>(p_indices.size() / 3, 1));
	const double extent = std::max({ hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], POINTS_ARE_SAME });
	const double triangle_size = std::sqrt(area / triangles);
	const double uv_size = std::max(std::sqrt(uv_area / triangles), UVS_ARE_SAME);
	const double scale = triangle_size / (TRIANGLE_SIZE * extent);
	const float normal = float(NORMAL_WEIGHT * scale), color = float(COLOR_WEIGHT * scale);
	const float uv = float(scale / (UV_DENSITY * uv_size));
	return { normal, normal, normal, uv, uv, color, color, color, color };
}

class Builder {
public:
	Builder(uint32_t p_material, bool p_voxelize, uint32_t p_extra_voxel_levels, const RayScene &p_scene) :
			material_(p_material), voxelize_(p_voxelize), extra_voxel_levels_(p_extra_voxel_levels), scene_(p_scene) {}

	// Appends vertices (p_attributes: one each, or none for the defaults); the index of the first.
	uint32_t add_vertices(const std::vector<float> &p_positions, const std::vector<float> &p_normals, const std::vector<VertexAttributes> &p_attributes) {
		const uint32_t first = uint32_t(mesh_.vertex_count());
		mesh_.positions.insert(mesh_.positions.end(), p_positions.begin(), p_positions.end());
		mesh_.normals.insert(mesh_.normals.end(), p_normals.begin(), p_normals.end());
		if (p_attributes.empty()) {
			mesh_.attributes.resize(mesh_.vertex_count());
		} else {
			mesh_.attributes.insert(mesh_.attributes.end(), p_attributes.begin(), p_attributes.end());
		}
		return first;
	}

	// A placed part at its coarsest (as an instanced child): its triangles
	// (into the vertices added) or voxel boxes are what its group merges;
	// drawn, the part's hierarchy is walked.
	void add_placement(uint32_t p_placement, const Cluster &p_cluster, Child &&p_child) {
		Cluster c = p_cluster;
		c.material = material_;
		c.placement = p_placement;
		mesh_.clusters.push_back(c);
		children_.push_back(std::move(p_child));
		placements_.push_back(uint32_t(mesh_.clusters.size() - 1));
	}

	// The hierarchy over p_indices and the placements added: one root.
	Mesh run(const std::vector<uint32_t> &p_indices) {
		// vertices that share a position but not a normal still share an edge
		position_id_.resize(mesh_.vertex_count());
		meshopt_generatePositionRemap(position_id_.data(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float));
		simplify_attributes_ = simplify_attributes(mesh_);
		std::vector<uint32_t> working = p_indices.empty() ? std::vector<uint32_t>() : add_clusters(p_indices, nullptr, 0.0f, 0, NO_GROUP);
		working.insert(working.end(), placements_.begin(), placements_.end());
		std::vector<uint32_t> roots;
		for (uint32_t level = 0; !working.empty() && level < MAX_LEVELS; ++level) {
			cluster_size_ = level_cluster_size(working);
			if (cluster_size_ == 0) {
				break;
			}
			const size_t before = elements_of(working);
			working = simplify_level(working, roots, level + 1);
			if (elements_of(working) >= before && working.size() > 1) {
				break; // a whole level that shed nothing would only repeat
			}
		}
		// whatever the level limit left is never made coarser: each its own root group
		for (uint32_t id : working) {
			groups_.push_back({ id });
		}
		build_hierarchy(mesh_, groups_);
		mesh_.roots = { 0 };
		return std::move(mesh_);
	}

private:
	// triangles and bricks of p_clusters
	size_t elements_of(const std::vector<uint32_t> &p_clusters) const {
		size_t n = 0;
		for (uint32_t id : p_clusters) {
			n += children_[id].elements;
		}
		return n;
	}

	// The most elements a cluster made from p_working may hold, or 0 when
	// p_working is done (as ClusterDAG's level loop): one triangle cluster
	// is a root; one voxel cluster goes on to the extra voxel root sizes.
	uint32_t level_cluster_size(const std::vector<uint32_t> &p_working) const {
		if (p_working.size() > 1) {
			return MAX_CLUSTER_TRIANGLES;
		}
		const Child &only = children_[p_working[0]];
		if (!only.voxel) {
			return 0;
		}
		for (uint32_t k = 0; k < extra_voxel_levels_ && k < std::size(EXTRA_VOXEL_ROOT_SIZES); ++k) {
			if (only.elements > EXTRA_VOXEL_ROOT_SIZES[k]) {
				return EXTRA_VOXEL_ROOT_SIZES[k];
			}
		}
		return 0;
	}

	// Splits p_indices into triangle clusters at p_level. They share
	// p_lod_bounds and p_lod_error, or (null bounds: full detail) take their
	// own bounds and 0.
	std::vector<uint32_t> add_clusters(const std::vector<uint32_t> &p_indices, const Sphere *p_lod_bounds, float p_lod_error, uint32_t p_level, int32_t p_group) {
		const size_t max_count = meshopt_buildMeshletsBound(p_indices.size(), MAX_CLUSTER_VERTICES, MAX_CLUSTER_TRIANGLES);
		std::vector<meshopt_Meshlet> meshlets(max_count);
		std::vector<uint32_t> local_vertices(p_indices.size());
		std::vector<uint8_t> local_triangles(p_indices.size());
		meshlets.resize(meshopt_buildMeshlets(meshlets.data(), local_vertices.data(), local_triangles.data(), p_indices.data(),
				p_indices.size(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float), MAX_CLUSTER_VERTICES,
				MAX_CLUSTER_TRIANGLES, 0.0f));
		std::vector<uint32_t> ids;
		for (const meshopt_Meshlet &m : meshlets) {
			ids.push_back(add_cluster(m, local_vertices, local_triangles, p_lod_bounds, p_lod_error, p_level, p_group));
		}
		return ids;
	}

	uint32_t add_cluster(const meshopt_Meshlet &p_m, const std::vector<uint32_t> &p_local_vertices,
			const std::vector<uint8_t> &p_local_triangles, const Sphere *p_lod_bounds, float p_lod_error, uint32_t p_level, int32_t p_group) {
		Cluster c;
		c.vertex_offset = uint32_t(mesh_.cluster_vertices.size());
		c.vertex_count = p_m.vertex_count;
		c.triangle_offset = uint32_t(mesh_.triangles.size());
		c.triangle_count = p_m.triangle_count;
		c.level = p_level;
		c.material = material_;
		const uint32_t *verts = &p_local_vertices[p_m.vertex_offset];
		mesh_.cluster_vertices.insert(mesh_.cluster_vertices.end(), verts, verts + p_m.vertex_count);
		Child child;
		for (uint32_t t = 0; t < p_m.triangle_count; ++t) {
			const uint8_t *tri = &p_local_triangles[p_m.triangle_offset + 3 * t];
			mesh_.triangles.push_back(uint32_t(tri[0]) | uint32_t(tri[1]) << 8 | uint32_t(tri[2]) << 16);
			child.indices.insert(child.indices.end(), { verts[tri[0]], verts[tri[1]], verts[tri[2]] });
			child.area += triangle_area(mesh_.positions, &child.indices[child.indices.size() - 3]);
		}
		c.bounds = sphere_of(meshopt_computeClusterBounds(child.indices.data(), child.indices.size(), mesh_.positions.data(), mesh_.vertex_count(), 3 * sizeof(float)));
		c.lod_bounds = p_lod_bounds ? *p_lod_bounds : c.bounds;
		c.lod_error = p_lod_error;
		child.vertices = p_m.vertex_count;
		child.elements = p_m.triangle_count;
		child.generating_group = p_group;
		mesh_.clusters.push_back(c);
		children_.push_back(std::move(child));
		return uint32_t(mesh_.clusters.size() - 1);
	}

	// The voxels of p_reduced in clusters of at most cluster_size_
	// bricks, split along their Morton order; the voxels a level dropped go
	// with the first, to be sampled again a level up.
	std::vector<uint32_t> add_voxel_clusters(Reduced &p_reduced, uint32_t p_level, int32_t p_group) {
		VoxelResult &r = p_reduced.voxel_result;
		std::vector<uint32_t> order(r.bricks.size());
		std::iota(order.begin(), order.end(), 0u);
		const auto morton = [&](uint32_t p_b) {
			const int32_t *p = r.bricks[p_b].position;
			return spread_bits(uint32_t(p[0])) | spread_bits(uint32_t(p[1])) << 1 | spread_bits(uint32_t(p[2])) << 2;
		};
		std::stable_sort(order.begin(), order.end(), [&](uint32_t p_a, uint32_t p_b) { return morton(p_a) < morton(p_b); });
		const size_t parts = (order.size() + cluster_size_ - 1) / cluster_size_;
		const float size = p_reduced.voxel_size;
		std::vector<uint32_t> ids;
		for (size_t k = 0; k < parts; ++k) {
			const size_t lo = order.size() * k / parts, hi = order.size() * (k + 1) / parts;
			Cluster c;
			c.brick_offset = uint32_t(mesh_.bricks.size());
			c.brick_count = uint32_t(hi - lo);
			c.level = p_level;
			c.material = material_;
			c.lod_bounds = p_reduced.lod;
			c.lod_error = p_reduced.error;
			Child child;
			child.voxel = true;
			child.generating_group = p_group;
			child.elements = c.brick_count;
			for (size_t i = lo; i < hi; ++i) {
				Brick b = r.bricks[order[i]];
				const uint32_t count = uint32_t(std::popcount(b.mask));
				const uint32_t first = uint32_t(mesh_.voxels.size());
				mesh_.voxels.insert(mesh_.voxels.end(), r.voxels.begin() + b.first_voxel, r.voxels.begin() + b.first_voxel + count);
				b.first_voxel = first;
				mesh_.bricks.push_back(b);
				child.vertices += count;
			}
			brick_voxel_boxes(&mesh_.bricks[c.brick_offset], c.brick_count, size, child.boxes);
			c.bounds = voxel_bounds(child.boxes);
			if (k == 0) {
				for (const VoxelKey &d : r.dropped) {
					const float half = 0.5f * size;
					child.boxes.push_back({ (d[0] + 0.5f) * size, (d[1] + 0.5f) * size, (d[2] + 0.5f) * size, half, half, half });
				}
			}
			mesh_.clusters.push_back(c);
			children_.push_back(std::move(child));
			ids.push_back(uint32_t(mesh_.clusters.size() - 1));
		}
		return ids;
	}

	// around the voxel centres, reaching their corners
	static Sphere voxel_bounds(const std::vector<std::array<float, 6>> &p_boxes) {
		std::vector<float> centres;
		for (const std::array<float, 6> &b : p_boxes) {
			centres.insert(centres.end(), { b[0], b[1], b[2] });
		}
		Sphere s = sphere_of(meshopt_computeSphereBounds(centres.data(), p_boxes.size(), 3 * sizeof(float), nullptr, 0));
		s.r += std::sqrt(3.0f) * p_boxes[0][3];
		return s;
	}

	// One level up: p_working grouped, each group made coarser in parallel,
	// then the results taken in order. Groups that won't reduce join r_roots.
	std::vector<uint32_t> simplify_level(const std::vector<uint32_t> &p_working, std::vector<uint32_t> &r_roots, uint32_t p_level) {
		const std::vector<std::vector<uint32_t>> groups = group_level(p_working);
		locks_ = shared_vertices(groups, r_roots);
		std::vector<Reduced> reduced(groups.size());
		parallel_rows(0, int(groups.size()) - 1, [&](int p_g) { reduced[size_t(p_g)] = reduce(groups[size_t(p_g)]); });
		std::vector<uint32_t> next;
		for (size_t g = 0; g < groups.size(); ++g) {
			const std::vector<uint32_t> &group = groups[g];
			const int32_t index = int32_t(groups_.size());
			groups_.push_back(group);
			group_bounds_.push_back(around(group));
			Reduced &r = reduced[g];
			if (!r.made) {
				r_roots.insert(r_roots.end(), group.begin(), group.end());
				continue;
			}
			for (uint32_t id : group) {
				mesh_.clusters[id].parent_lod_bounds = r.lod;
				mesh_.clusters[id].parent_error = r.error;
				children_[id] = {}; // replaced by coarser clusters: never grouped or locked against again
			}
			const std::vector<uint32_t> made = r.voxels ? add_voxel_clusters(r, p_level, index) : add_clusters(r.simplified, &r.lod, r.error, p_level, index);
			next.insert(next.end(), made.begin(), made.end());
		}
		return next;
	}

	Sphere around(const std::vector<uint32_t> &p_group) const {
		std::vector<Sphere> spheres;
		for (uint32_t id : p_group) {
			spheres.push_back(mesh_.clusters[id].bounds);
		}
		return enclosing(spheres);
	}

	// A small level is one group; else triangle clusters are grouped by
	// shared edges, voxel clusters by position, and a lone one of either
	// kind joins the others (ClusterDAG).
	std::vector<std::vector<uint32_t>> group_level(const std::vector<uint32_t> &p_working) const {
		if (p_working.size() <= MAX_GROUP) {
			return { p_working };
		}
		std::vector<uint32_t> triangles, voxels;
		for (uint32_t id : p_working) {
			(children_[id].voxel ? voxels : triangles).push_back(id);
		}
		if (triangles.size() == 1) {
			voxels = p_working;
			triangles.clear();
		} else if (voxels.size() == 1) {
			triangles = p_working;
			voxels.clear();
		}
		std::vector<std::vector<uint32_t>> groups = partition(triangles);
		std::vector<std::vector<uint32_t>> by_position = group_voxels(voxels);
		groups.insert(groups.end(), by_position.begin(), by_position.end());
		return groups;
	}

	std::vector<std::vector<uint32_t>> partition(const std::vector<uint32_t> &p_clusters) const {
		if (p_clusters.empty()) {
			return {};
		}
		std::vector<uint32_t> flat, counts;
		for (uint32_t id : p_clusters) {
			flat.insert(flat.end(), children_[id].indices.begin(), children_[id].indices.end());
			counts.push_back(uint32_t(children_[id].indices.size()));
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

	// GroupVoxelClusters: start from the clusters each group made, then
	// merge neighbours along a Morton order, the pair whose bounds grow
	// least, while either is under MIN_VOXEL_GROUP and both fit MAX_VOXEL_GROUP.
	std::vector<std::vector<uint32_t>> group_voxels(const std::vector<uint32_t> &p_clusters) const {
		std::map<int32_t, size_t> by_group;
		std::vector<std::vector<uint32_t>> groups;
		std::vector<Sphere> bounds;
		for (uint32_t id : p_clusters) {
			const int32_t gen = children_[id].generating_group;
			const auto it = gen == NO_GROUP ? by_group.end() : by_group.find(gen);
			if (it != by_group.end()) {
				groups[it->second].push_back(id);
				continue;
			}
			if (gen != NO_GROUP) {
				by_group[gen] = groups.size();
			}
			groups.push_back({ id });
			bounds.push_back(gen == NO_GROUP ? mesh_.clusters[id].bounds : group_bounds_[size_t(gen)]);
		}
		if (groups.size() < 2) {
			return groups;
		}
		std::vector<uint32_t> order(groups.size());
		std::iota(order.begin(), order.end(), 0u);
		morton_sort(bounds, order);
		while (order.size() > 1 && merge_pass(groups, bounds, order)) {
		}
		std::vector<std::vector<uint32_t>> out;
		for (uint32_t g : order) {
			out.push_back(std::move(groups[g]));
		}
		return out;
	}

	static void morton_sort(const std::vector<Sphere> &p_bounds, std::vector<uint32_t> &r_order) {
		float lo[3] = { 3e38f, 3e38f, 3e38f }, hi[3] = { -3e38f, -3e38f, -3e38f };
		for (const Sphere &s : p_bounds) {
			const float c[3] = { s.x, s.y, s.z };
			for (int a = 0; a < 3; ++a) {
				lo[a] = std::min(lo[a], c[a]);
				hi[a] = std::max(hi[a], c[a]);
			}
		}
		const float extent = std::max({ hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], 1e-20f });
		std::vector<uint32_t> keys(p_bounds.size());
		for (size_t i = 0; i < p_bounds.size(); ++i) {
			const float c[3] = { p_bounds[i].x, p_bounds[i].y, p_bounds[i].z };
			uint32_t k = 0;
			for (int a = 0; a < 3; ++a) {
				k |= spread_bits(uint32_t((c[a] - lo[a]) / extent * MORTON_SCALE)) << a;
			}
			keys[i] = k;
		}
		std::stable_sort(r_order.begin(), r_order.end(), [&](uint32_t p_a, uint32_t p_b) { return keys[p_a] < keys[p_b]; });
	}

	// One pass of merging mutual least-cost pairs; false if none could merge.
	static bool merge_pass(std::vector<std::vector<uint32_t>> &r_groups, std::vector<Sphere> &r_bounds, std::vector<uint32_t> &r_order) {
		const int n = int(r_order.size());
		std::vector<int> best(size_t(n), -1);
		bool any = false;
		for (int i = 0; i < n; ++i) {
			float least = FLT_MAX;
			const size_t a = r_groups[r_order[i]].size();
			for (int j = std::max(i - VOXEL_MERGE_RADIUS, 0); j < std::min(i + VOXEL_MERGE_RADIUS + 1, n); ++j) {
				const size_t b = r_groups[r_order[j]].size();
				if (j == i || !(a < MIN_VOXEL_GROUP || b < MIN_VOXEL_GROUP) || a + b > MAX_VOXEL_GROUP) {
					continue;
				}
				const float cost = enclosing({ r_bounds[r_order[i]], r_bounds[r_order[j]] }).r;
				if (cost < least) {
					least = cost;
					best[size_t(i)] = j;
					any = true;
				}
			}
		}
		if (!any) {
			return false;
		}
		std::vector<uint32_t> kept;
		for (int i = 0; i < n; ++i) {
			const int j = best[size_t(i)];
			const bool mutual = j >= 0 && best[size_t(j)] == i;
			if (mutual && i > j) {
				continue; // the left of the pair took it
			}
			if (mutual) {
				std::vector<uint32_t> &left = r_groups[r_order[i]];
				std::vector<uint32_t> &right = r_groups[r_order[j]];
				left.insert(left.end(), right.begin(), right.end());
				right.clear();
				r_bounds[r_order[i]] = enclosing({ r_bounds[r_order[i]], r_bounds[r_order[j]] });
			}
			kept.push_back(r_order[i]);
		}
		r_order = std::move(kept);
		return true;
	}

	// meshopt lock flags per vertex: the ends of a group's external edges,
	// those its triangles share with another group's or a root's, so
	// neighbours keep their shared edges; a vertex a neighbour only touches
	// may still move
	std::vector<uint8_t> shared_vertices(const std::vector<std::vector<uint32_t>> &p_groups, const std::vector<uint32_t> &p_roots) const {
		// each edge (by position, either way round) and the group that has it; NO_GROUP once two have
		std::unordered_map<uint64_t, int32_t> owner;
		std::vector<uint8_t> external(position_id_.size(), 0);
		const auto edge_key = [](uint32_t p_a, uint32_t p_b) { return uint64_t(std::min(p_a, p_b)) << 32 | std::max(p_a, p_b); };
		const auto claim = [&](uint32_t p_cluster, int32_t p_group) {
			const std::vector<uint32_t> &tri = children_[p_cluster].indices;
			for (size_t t = 0; t + 2 < tri.size(); t += 3) {
				for (int k = 0; k < 3; ++k) {
					const uint32_t a = position_id_[tri[t + k]], b = position_id_[tri[t + (k + 1) % 3]];
					const auto [it, fresh] = owner.emplace(edge_key(a, b), p_group);
					if (fresh || it->second == p_group) {
						continue;
					}
					external[a] = 1;
					external[b] = 1;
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
			locks[v] = external[position_id_[v]] ? meshopt_SimplifyVertex_Lock : 0;
		}
		return locks;
	}

	// ReduceGroup: the group as triangles (if all its children are), then,
	// where voxels may be used, as voxels if those come out closer.
	Reduced reduce(const std::vector<uint32_t> &p_group) const {
		Reduced r;
		std::vector<uint32_t> merged;
		std::vector<Sphere> child_lods;
		bool all_triangles = true;
		uint32_t vertices = 0, elements = 0;
		double area = 0.0;
		float error = 0.0f;
		for (uint32_t id : p_group) {
			const Child &c = children_[id];
			merged.insert(merged.end(), c.indices.begin(), c.indices.end());
			child_lods.push_back(mesh_.clusters[id].lod_bounds);
			error = std::max(error, mesh_.clusters[id].lod_error);
			all_triangles = all_triangles && !c.voxel;
			vertices += c.vertices;
			elements += c.elements;
			area += c.area;
		}
		r.lod = enclosing(child_lods);
		float simplify_error = FLT_MAX;
		if (all_triangles) {
			simplify_error = simplify(merged, r.simplified);
		}
		const bool voxels = voxelize_ || !all_triangles;
		if (voxels && make_voxels(p_group, std::max(error, 0.0f), vertices, elements, area, simplify_error, r)) {
			r.made = true;
			r.voxels = true;
			r.error = std::max(error, r.voxel_size);
			return r;
		}
		if (!all_triangles) {
			return r;
		}
		r.made = true;
		if (r.simplified.empty()) {
			// no edge would collapse: the group goes up as it is, its children's
			// error kept, to be grouped anew next level
			r.simplified = merged;
			r.error = error;
			return r;
		}
		r.error = std::max(error, simplify_error);
		return r;
	}

	// merged toward half (whatever it reaches is kept); the error, or
	// FLT_MAX if nothing could go. Collapses may cross attribute seams.
	float simplify(const std::vector<uint32_t> &p_merged, std::vector<uint32_t> &r_simplified) const {
		r_simplified.resize(p_merged.size());
		const size_t target = p_merged.size() / 6 * 3;
		float error = 0.0f;
		const std::array<float, SIMPLIFY_ATTRIBUTES> weights = simplify_weights(mesh_, p_merged);
		const unsigned int options = meshopt_SimplifyErrorAbsolute | meshopt_SimplifySparse | meshopt_SimplifyPermissive;
		r_simplified.resize(meshopt_simplifyWithAttributes(r_simplified.data(), p_merged.data(), p_merged.size(), mesh_.positions.data(),
				mesh_.vertex_count(), 3 * sizeof(float), simplify_attributes_.data(), SIMPLIFY_ATTRIBUTES * sizeof(float), weights.data(),
				SIMPLIFY_ATTRIBUTES, locks_.data(), target, FLT_MAX, options, &error));
		if (r_simplified.empty() || r_simplified.size() >= p_merged.size()) {
			r_simplified.clear();
			return FLT_MAX;
		}
		return error;
	}

	// ReduceGroup's voxel path: voxels sized from the group's area (and never
	// finer than its children), grown until they fit; used if that size is
	// under p_simplify_error.
	bool make_voxels(const std::vector<uint32_t> &p_group, float p_child_error, uint32_t p_vertices, uint32_t p_elements,
			double p_area, float p_simplify_error, Reduced &r_out) const {
		// GetMaxParents: two clusters' worth of elements per parent
		const uint32_t per_parent = 2 * cluster_size_;
		const uint32_t parents = std::max(1u, (p_elements + per_parent - 1) / per_parent);
		const size_t target_bricks = size_t(parents) * cluster_size_;
		const size_t target_voxels = std::max<size_t>(1, size_t(p_vertices) * 3 / 4);
		float size = float(std::sqrt(p_area / double(target_voxels))) * VOXEL_SIZE_FACTOR;
		size = std::max(size, p_child_error);
		if (!(size > 0.0f)) {
			return false;
		}
		VoxelSource source;
		for (uint32_t id : p_group) {
			const Child &c = children_[id];
			for (size_t t = 0; t < c.indices.size(); t += 3) {
				std::array<float, 9> tri;
				for (int k = 0; k < 3; ++k) {
					std::copy_n(&mesh_.positions[3 * c.indices[t + k]], 3, &tri[3 * k]);
				}
				source.triangles.push_back(tri);
			}
			source.boxes.insert(source.boxes.end(), c.boxes.begin(), c.boxes.end());
		}
		for (int tries = 0; tries < MAX_VOXEL_TRIES && size < p_simplify_error; ++tries) {
			VoxelResult result = voxelize(source, size, scene_);
			if (result.voxels.size() <= target_voxels && result.bricks.size() <= target_bricks) {
				r_out.voxel_result = std::move(result);
				r_out.voxel_size = size;
				return true;
			}
			size *= VOXEL_GROWTH;
		}
		return false;
	}

	uint32_t material_;
	bool voxelize_;
	uint32_t extra_voxel_levels_;
	uint32_t cluster_size_ = MAX_CLUSTER_TRIANGLES; // the most elements a cluster made this level holds
	const RayScene &scene_; // the full-detail mesh the voxels are sampled against
	Mesh mesh_;
	std::vector<uint32_t> position_id_;
	std::vector<float> simplify_attributes_; // SIMPLIFY_ATTRIBUTES per vertex
	std::vector<uint8_t> locks_; // meshopt lock flags per vertex, this level
	std::vector<Child> children_; // per cluster, while it can still be grouped
	// every group made, simplified or not: each cluster is in exactly one
	std::vector<std::vector<uint32_t>> groups_;
	std::vector<Sphere> group_bounds_;
	std::vector<uint32_t> placements_;
};

bool all_finite(const std::vector<float> &p_values) {
	return std::all_of(p_values.begin(), p_values.end(), [](float p_x) { return std::isfinite(p_x); });
}

bool attributes_finite(const VertexAttributes &p_a) {
	const float *fields[] = { p_a.tangent, p_a.uv, p_a.uv2, p_a.color };
	const int sizes[] = { 4, 2, 2, 4 };
	for (int f = 0; f < 4; ++f) {
		if (!std::all_of(fields[f], fields[f] + sizes[f], [](float p_x) { return std::isfinite(p_x); })) {
			return false;
		}
	}
	return true;
}

std::string check_geometry(const Geometry &p_g) {
	const size_t vertex_count = p_g.positions.size() / 3;
	if (p_g.positions.size() % 3 != 0 || p_g.normals.size() != p_g.positions.size() || p_g.indices.size() % 3 != 0) {
		return "positions and normals need xyz per vertex, indices three per triangle";
	}
	if (p_g.indices.empty() || vertex_count >= UINT32_MAX) {
		return "no triangles, or too many vertices";
	}
	if (!all_finite(p_g.positions) || !all_finite(p_g.normals)) {
		return "a position or normal is not finite";
	}
	if (*std::max_element(p_g.indices.begin(), p_g.indices.end()) >= vertex_count) {
		return "an index points past the last vertex";
	}
	if (!p_g.attributes.empty() && p_g.attributes.size() != vertex_count) {
		return "attributes need one per vertex, or none";
	}
	return std::all_of(p_g.attributes.begin(), p_g.attributes.end(), attributes_finite) ? "" : "an attribute is not finite";
}

const float IDENTITY[12] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0 };

// A part at its coarsest: its root clusters' triangles and voxels, as a
// placement child sees them, in the part's frame.
struct Coarsest {
	std::vector<uint32_t> indices; // into the part's vertices
	std::vector<std::array<float, 6>> boxes;
	Sphere bounds, lod_bounds;
	float lod_error = 0.0f;
	double area = 0.0;
	uint32_t vertices = 0, elements = 0;
};

Coarsest coarsest(const Mesh &p_part) {
	Coarsest out;
	std::vector<Sphere> lods;
	for (const Cluster &c : p_part.clusters) {
		if (c.parent_error != ROOT_PARENT_ERROR) {
			continue;
		}
		for (uint32_t t = 0; t < c.triangle_count; ++t) {
			const uint32_t tri = p_part.triangles[c.triangle_offset + t];
			for (int k = 0; k < 3; ++k) {
				out.indices.push_back(p_part.cluster_vertices[c.vertex_offset + ((tri >> (8 * k)) & 0xff)]);
			}
			out.area += triangle_area(p_part.positions, &out.indices[out.indices.size() - 3]);
		}
		brick_voxel_boxes(&p_part.bricks[c.brick_offset], c.brick_count, c.lod_error, out.boxes);
		out.vertices += c.vertex_count;
		out.elements += c.triangle_count + c.brick_count;
		lods.push_back(c.lod_bounds);
		out.lod_error = std::max(out.lod_error, c.lod_error);
	}
	out.vertices += uint32_t(out.boxes.size());
	out.lod_bounds = enclosing(lods);
	out.bounds = p_part.nodes[0].bounds;
	return out;
}

// a part's vertex attributes at a placement: the tangent turned with it
VertexAttributes placed_attributes(VertexAttributes p_a, const Placement &p_place) {
	float t[3];
	transform(p_place.rows, p_a.tangent, 0.0f, t);
	const float len = std::max(std::hypot(t[0], t[1], t[2]), 1e-20f);
	for (int k = 0; k < 3; ++k) {
		p_a.tangent[k] = t[k] / len;
	}
	return p_a;
}

// The part's coarsest placed by p_place: triangles on new vertices in
// r_builder, voxels as placed boxes (AABBs of the placed voxels).
void place(Builder &r_builder, uint32_t p_index, const Placement &p_place, const Mesh &p_part, const Coarsest &p_coarse) {
	std::unordered_map<uint32_t, uint32_t> local;
	std::vector<float> positions, normals;
	std::vector<VertexAttributes> attributes;
	Child child;
	for (uint32_t v : p_coarse.indices) {
		const auto [it, fresh] = local.emplace(v, uint32_t(local.size()));
		if (fresh) {
			float p[3], n[3];
			transform(p_place.rows, &p_part.positions[3 * v], 1.0f, p);
			transform(p_place.rows, &p_part.normals[3 * v], 0.0f, n);
			const float len = std::max(std::hypot(n[0], n[1], n[2]), 1e-20f);
			positions.insert(positions.end(), p, p + 3);
			normals.insert(normals.end(), { n[0] / len, n[1] / len, n[2] / len });
			attributes.push_back(placed_attributes(p_part.attributes[v], p_place));
		}
		child.indices.push_back(it->second);
	}
	const uint32_t first = r_builder.add_vertices(positions, normals, attributes);
	for (uint32_t &i : child.indices) {
		i += first;
	}
	for (const std::array<float, 6> &b : p_coarse.boxes) {
		std::array<float, 6> placed;
		transform(p_place.rows, b.data(), 1.0f, placed.data());
		for (int r = 0; r < 3; ++r) {
			placed[3 + r] = std::fabs(p_place.rows[4 * r]) * b[3] + std::fabs(p_place.rows[4 * r + 1]) * b[4] + std::fabs(p_place.rows[4 * r + 2]) * b[5];
		}
		child.boxes.push_back(placed);
	}
	child.voxel = child.indices.empty();
	child.area = p_coarse.area * p_place.scale * p_place.scale;
	child.vertices = p_coarse.vertices;
	child.elements = p_coarse.elements;
	Cluster c;
	c.bounds = transform(p_place.rows, p_place.scale, p_coarse.bounds);
	c.lod_bounds = transform(p_place.rows, p_place.scale, p_coarse.lod_bounds);
	c.lod_error = p_coarse.lod_error * p_place.scale;
	r_builder.add_placement(p_index, c, std::move(child));
}

std::string check_placements(const std::vector<Geometry> &p_parts, const std::vector<Placement> &p_placements) {
	if (p_parts.empty() || p_placements.empty()) {
		return "no parts, or nothing placed";
	}
	for (const Geometry &g : p_parts) {
		if (g.material != p_parts[0].material || g.voxelize != p_parts[0].voxelize) {
			return "placed parts of different materials can't merge";
		}
	}
	for (const Placement &p : p_placements) {
		const bool finite = std::all_of(p.rows, p.rows + 12, [](float p_x) { return std::isfinite(p_x); });
		if (p.part >= p_parts.size() || !finite || !std::isfinite(p.scale) || p.scale <= 0.0f) {
			return "a placement's part or transform is invalid";
		}
	}
	return "";
}

Mesh build_with(const Geometry &p_geometry, uint32_t p_extra_voxel_levels, std::string &r_error) {
	r_error = check_geometry(p_geometry);
	if (!r_error.empty()) {
		return {};
	}
	RayScene scene;
	if (p_geometry.voxelize) {
		scene.add_instance(scene.add_triangles(p_geometry), IDENTITY);
		scene.build();
	}
	Builder builder(p_geometry.material, p_geometry.voxelize, p_extra_voxel_levels, scene);
	builder.add_vertices(p_geometry.positions, p_geometry.normals, p_geometry.attributes);
	return builder.run(p_geometry.indices);
}

} // namespace

Mesh build(const Geometry &p_geometry, std::string &r_error) {
	return build_with(p_geometry, TOP_EXTRA_VOXEL_LEVELS, r_error);
}

Mesh build_placed(const std::vector<Geometry> &p_parts, const std::vector<Placement> &p_placements, std::string &r_error) {
	r_error = check_placements(p_parts, p_placements);
	std::vector<Mesh> parts;
	for (size_t i = 0; r_error.empty() && i < p_parts.size(); ++i) {
		parts.push_back(build_with(p_parts[i], PART_EXTRA_VOXEL_LEVELS, r_error));
	}
	if (!r_error.empty()) {
		return {};
	}
	// the voxels sample the placed parts at full detail
	RayScene scene;
	if (p_parts[0].voxelize) {
		std::vector<uint32_t> sets;
		for (const Geometry &g : p_parts) {
			sets.push_back(scene.add_triangles(g));
		}
		for (const Placement &p : p_placements) {
			scene.add_instance(sets[p.part], p.rows);
		}
		scene.build();
	}
	std::vector<Coarsest> coarse;
	for (const Mesh &part : parts) {
		coarse.push_back(coarsest(part));
	}
	Builder builder(p_parts[0].material, p_parts[0].voxelize, TOP_EXTRA_VOXEL_LEVELS, scene);
	for (uint32_t i = 0; i < p_placements.size(); ++i) {
		place(builder, i, p_placements[i], parts[p_placements[i].part], coarse[p_placements[i].part]);
	}
	std::vector<Mesh> all;
	all.push_back(builder.run({}));
	all[0].placements = p_placements;
	for (Mesh &part : parts) {
		part.parts = std::move(part.roots);
		part.roots.clear();
		all.push_back(std::move(part));
	}
	return combine(std::move(all));
}

Mesh combine(std::vector<Mesh> &&p_meshes) {
	Mesh out;
	for (Mesh &m : p_meshes) {
		const uint32_t vertices = uint32_t(out.vertex_count()), cluster_vertices = uint32_t(out.cluster_vertices.size());
		const uint32_t triangles = uint32_t(out.triangles.size()), clusters = uint32_t(out.clusters.size());
		const uint32_t groups = uint32_t(out.groups.size()), nodes = uint32_t(out.nodes.size());
		const uint32_t parts = uint32_t(out.parts.size()), placements = uint32_t(out.placements.size());
		const uint32_t bricks = uint32_t(out.bricks.size()), voxels = uint32_t(out.voxels.size());
		out.positions.insert(out.positions.end(), m.positions.begin(), m.positions.end());
		out.normals.insert(out.normals.end(), m.normals.begin(), m.normals.end());
		out.attributes.insert(out.attributes.end(), m.attributes.begin(), m.attributes.end());
		for (uint32_t v : m.cluster_vertices) {
			out.cluster_vertices.push_back(v + vertices);
		}
		out.triangles.insert(out.triangles.end(), m.triangles.begin(), m.triangles.end());
		for (Cluster c : m.clusters) {
			c.vertex_offset += cluster_vertices;
			c.triangle_offset += triangles;
			c.brick_offset += bricks;
			c.placement = c.placement == NO_PLACEMENT ? NO_PLACEMENT : c.placement + placements;
			out.clusters.push_back(c);
		}
		for (Group g : m.groups) {
			g.first_cluster += clusters;
			out.groups.push_back(g);
		}
		for (Node n : m.nodes) {
			n.first += n.leaf ? groups : nodes;
			out.nodes.push_back(n);
		}
		for (uint32_t r : m.roots) {
			out.roots.push_back(r + nodes);
		}
		for (uint32_t p : m.parts) {
			out.parts.push_back(p + nodes);
		}
		for (Placement p : m.placements) {
			p.part += parts;
			out.placements.push_back(p);
		}
		for (Brick b : m.bricks) {
			b.first_voxel += voxels;
			out.bricks.push_back(b);
		}
		out.voxels.insert(out.voxels.end(), m.voxels.begin(), m.voxels.end());
		out.materials.insert(out.materials.end(), m.materials.begin(), m.materials.end());
		out.material_names.insert(out.material_names.end(), m.material_names.begin(), m.material_names.end());
	}
	return out;
}

} // namespace regolith::talus
