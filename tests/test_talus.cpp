// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <algorithm>
#include <cfloat>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <fstream>
#include <map>
#include <numbers>
#include <set>
#include <utility>

#include <meshoptimizer.h>

#include "../core/src/talus_raytrace.hpp"
#include "../core/src/talus_voxel.hpp"
#include "regolith/talus.hpp"
#include "test.hpp"

namespace regolith::test {

namespace {

using talus::Cluster;
using talus::Mesh;

// A closed unit sphere: RINGS latitude rings between two poles, SEGMENTS
// around, every vertex shared. About 2 * RINGS * SEGMENTS triangles.
constexpr int RINGS = 120;
constexpr int SEGMENTS = 240;
// the closed sphere's coarsest clusters together hold under this share
// of its triangles: the hierarchy reaches far
constexpr double MAX_ROOT_SHARE = 0.02;
// thresholds the crack test cuts at, as shares of the largest error
constexpr double CUT_SHARES[] = { 0.0, 0.01, 0.05, 0.2, 0.5, 1.0 };

using talus::Geometry;
using talus::VertexAttributes;

Geometry sphere() {
	Geometry in;
	const auto vertex = [&](double p_lat, double p_lon) {
		const float p[3] = { float(std::cos(p_lat) * std::cos(p_lon)), float(std::cos(p_lat) * std::sin(p_lon)), float(std::sin(p_lat)) };
		in.positions.insert(in.positions.end(), p, p + 3);
		in.normals.insert(in.normals.end(), p, p + 3);
	};
	const uint32_t south = 0;
	vertex(-std::numbers::pi / 2, 0.0);
	for (int r = 1; r <= RINGS; ++r) {
		for (int s = 0; s < SEGMENTS; ++s) {
			vertex(-std::numbers::pi / 2 + std::numbers::pi * r / (RINGS + 1), 2 * std::numbers::pi * s / SEGMENTS);
		}
	}
	const uint32_t north = uint32_t(in.positions.size() / 3);
	vertex(std::numbers::pi / 2, 0.0);
	const auto at = [](int p_ring, int p_seg) { return uint32_t(1 + (p_ring - 1) * SEGMENTS + p_seg % SEGMENTS); };
	for (int s = 0; s < SEGMENTS; ++s) {
		in.indices.insert(in.indices.end(), { south, at(1, s + 1), at(1, s) });
		in.indices.insert(in.indices.end(), { north, at(RINGS, s), at(RINGS, s + 1) });
		for (int r = 1; r < RINGS; ++r) {
			in.indices.insert(in.indices.end(), { at(r, s), at(r, s + 1), at(r + 1, s + 1) });
			in.indices.insert(in.indices.end(), { at(r, s), at(r + 1, s + 1), at(r + 1, s) });
		}
	}
	return in;
}

const Mesh &built_sphere() {
	static const Mesh mesh = [] {
		std::string error;
		Mesh m = talus::build(sphere(), error);
		CHECK(error.empty());
		m.materials.resize(1);
		return m;
	}();
	return mesh;
}

// A flat disc parallel to the xz plane, like a leaf card: DISC_RINGS rings
// of DISC_SEGMENTS around a centre, radius 1, DISC_Y_M up (off voxel
// boundaries). Open: its rim is a border.
constexpr int DISC_RINGS = 4;
constexpr int DISC_SEGMENTS = 12;
constexpr float DISC_Y_M = 0.031f;
// discs placed on a PLACED_SIDE square, PLACED_LAYERS high, a PLACED_STEP_M apart
constexpr int PLACED_SIDE = 10;
constexpr int PLACED_LAYERS = 6;
constexpr float PLACED_STEP_M = 3.0f;

Geometry disc() {
	Geometry g;
	const auto vertex = [&](double p_r, double p_a) {
		g.positions.insert(g.positions.end(), { float(p_r * std::cos(p_a)), DISC_Y_M, float(p_r * std::sin(p_a)) });
		g.normals.insert(g.normals.end(), { 0.0f, 1.0f, 0.0f });
	};
	vertex(0.0, 0.0);
	for (int r = 1; r <= DISC_RINGS; ++r) {
		for (int s = 0; s < DISC_SEGMENTS; ++s) {
			vertex(double(r) / DISC_RINGS, 2 * std::numbers::pi * s / DISC_SEGMENTS);
		}
	}
	const auto at = [](int p_ring, int p_seg) { return uint32_t(1 + (p_ring - 1) * DISC_SEGMENTS + p_seg % DISC_SEGMENTS); };
	for (int s = 0; s < DISC_SEGMENTS; ++s) {
		g.indices.insert(g.indices.end(), { 0u, at(1, s + 1), at(1, s) });
		for (int r = 1; r < DISC_RINGS; ++r) {
			g.indices.insert(g.indices.end(), { at(r, s), at(r, s + 1), at(r + 1, s + 1) });
			g.indices.insert(g.indices.end(), { at(r, s), at(r + 1, s + 1), at(r + 1, s) });
		}
	}
	return g;
}

std::vector<talus::Placement> disc_placements() {
	std::vector<talus::Placement> out;
	for (int y = 0; y < PLACED_LAYERS; ++y) {
		for (int x = 0; x < PLACED_SIDE; ++x) {
			for (int z = 0; z < PLACED_SIDE; ++z) {
				// turned about y by a different angle each, unit scale
				const float a = 0.37f * float(out.size());
				talus::Placement p;
				const float rows[12] = { std::cos(a), 0, std::sin(a), x * PLACED_STEP_M, 0, 1, 0, y * PLACED_STEP_M,
					-std::sin(a), 0, std::cos(a), z * PLACED_STEP_M };
				std::copy(rows, rows + 12, p.rows);
				out.push_back(p);
			}
		}
	}
	return out;
}

const Mesh &built_discs() {
	static const Mesh mesh = [] {
		std::string error;
		Geometry part = disc();
		part.voxelize = true;
		Mesh m = talus::build_placed({ part }, disc_placements(), error);
		CHECK(error.empty());
		m.materials.resize(1);
		return m;
	}();
	return mesh;
}

size_t triangle_count_where(const Mesh &p_mesh, bool (*p_keep)(const Cluster &)) {
	size_t n = 0;
	for (const Cluster &c : p_mesh.clusters) {
		n += p_keep(c) ? c.triangle_count : 0;
	}
	return n;
}

bool contains(const talus::Sphere &p_outer, const talus::Sphere &p_inner) {
	const double d = std::hypot(p_outer.x - p_inner.x, p_outer.y - p_inner.y, p_outer.z - p_inner.z);
	return d + p_inner.r <= p_outer.r * (1.0 + 1e-5) + 1e-6;
}

// Edges of the clusters drawn at p_threshold (own error within it, parent's
// beyond it), by welded position: on a closed mesh each must be used twice.
size_t open_edges_at(const Mesh &p_mesh, float p_threshold) {
	std::vector<uint32_t> weld(p_mesh.vertex_count());
	meshopt_generatePositionRemap(weld.data(), p_mesh.positions.data(), p_mesh.vertex_count(), 3 * sizeof(float));
	std::map<std::pair<uint32_t, uint32_t>, int> uses;
	for (const Cluster &c : p_mesh.clusters) {
		if (!(c.lod_error <= p_threshold && c.parent_error > p_threshold)) {
			continue;
		}
		for (uint32_t t = 0; t < c.triangle_count; ++t) {
			const uint32_t tri = p_mesh.triangles[c.triangle_offset + t];
			uint32_t v[3];
			for (int k = 0; k < 3; ++k) {
				v[k] = weld[p_mesh.cluster_vertices[c.vertex_offset + ((tri >> (8 * k)) & 0xff)]];
			}
			for (int k = 0; k < 3; ++k) {
				++uses[std::minmax(v[k], v[(k + 1) % 3])];
			}
		}
	}
	size_t open = 0;
	for (const auto &[edge, count] : uses) {
		open += count != 2 ? 1 : 0;
	}
	return open;
}

// The clusters drawn at p_threshold (m), tested one by one.
std::set<uint32_t> cut_by_every_cluster(const Mesh &p_mesh, float p_threshold) {
	std::set<uint32_t> out;
	for (uint32_t i = 0; i < p_mesh.clusters.size(); ++i) {
		const Cluster &c = p_mesh.clusters[i];
		if (c.lod_error <= p_threshold && c.parent_error > p_threshold) {
			out.insert(i);
		}
	}
	return out;
}

// The same, walking the hierarchy down from the root and skipping every
// node whose largest parent error is within p_threshold, as the GPU does.
// A placement cluster walks on into its part (unit scale here), recorded
// as cluster index + PLACED_KEY * (placement + 1).
constexpr uint64_t PLACED_KEY = 1ull << 32;
void walk(const Mesh &p_mesh, uint32_t p_node, float p_threshold, std::set<uint64_t> &r_out, uint64_t p_key = 0) {
	const talus::Node &n = p_mesh.nodes[p_node];
	if (n.max_parent_error <= p_threshold) {
		return;
	}
	for (uint32_t k = 0; k < n.count; ++k) {
		if (!n.leaf) {
			walk(p_mesh, n.first + k, p_threshold, r_out, p_key);
			continue;
		}
		const talus::Group &g = p_mesh.groups[n.first + k];
		if (g.parent_error <= p_threshold) {
			continue;
		}
		for (uint32_t c = g.first_cluster; c < g.first_cluster + g.cluster_count; ++c) {
			const Cluster &cluster = p_mesh.clusters[c];
			if (cluster.placement != talus::NO_PLACEMENT) {
				const uint32_t part = p_mesh.placements[cluster.placement].part;
				walk(p_mesh, p_mesh.parts[part], p_threshold, r_out, PLACED_KEY * (cluster.placement + 1));
				continue;
			}
			if (cluster.lod_error <= p_threshold) {
				r_out.insert(p_key + c);
			}
		}
	}
}

float largest_error(const Mesh &p_mesh) {
	float largest = 0.0f;
	for (const Cluster &c : p_mesh.clusters) {
		largest = std::max(largest, c.lod_error);
	}
	return largest;
}

std::string temp_path(const char *p_name) {
	return std::string("/tmp/regolith_test_") + p_name + ".rgt";
}

} // namespace

TEST_CASE(talus_clusters_fit_the_format) {
	for (const Cluster &c : built_sphere().clusters) {
		CHECK(c.triangle_count >= 1 && c.triangle_count <= talus::MAX_CLUSTER_TRIANGLES);
		CHECK(c.vertex_count >= 3 && c.vertex_count <= talus::MAX_CLUSTER_VERTICES);
	}
}

TEST_CASE(talus_full_detail_holds_every_input_triangle) {
	const size_t input_triangles = sphere().indices.size() / 3;
	CHECK(triangle_count_where(built_sphere(), [](const Cluster &c) { return c.level == 0; }) == input_triangles);
}

TEST_CASE(talus_coarser_never_has_less_error_or_a_smaller_sphere) {
	for (const Cluster &c : built_sphere().clusters) {
		if (c.parent_error == talus::ROOT_PARENT_ERROR) {
			continue;
		}
		CHECK(c.parent_error >= c.lod_error);
		CHECK(contains(c.parent_lod_bounds, c.lod_bounds));
	}
}

TEST_CASE(talus_hierarchy_reaches_a_few_coarse_clusters) {
	const Mesh &m = built_sphere();
	const size_t input_triangles = sphere().indices.size() / 3;
	const size_t root_triangles = triangle_count_where(m, [](const Cluster &c) { return c.parent_error == talus::ROOT_PARENT_ERROR; });
	std::printf("  %zu triangles -> %zu clusters; roots hold %zu triangles\n", input_triangles, m.clusters.size(), root_triangles);
	CHECK(double(root_triangles) < MAX_ROOT_SHARE * double(input_triangles));
}

TEST_CASE(talus_every_cut_of_a_closed_mesh_is_closed) {
	const Mesh &m = built_sphere();
	CHECK(largest_error(m) > 0.0f);
	for (double share : CUT_SHARES) {
		const size_t open = open_edges_at(m, float(share * largest_error(m)));
		if (open != 0) {
			std::printf("  cut at %.0f%% of the largest error: %zu open edges\n", share * 100.0, open);
		}
		CHECK(open == 0);
	}
}

TEST_CASE(talus_groups_hold_every_cluster_once_with_one_parent) {
	const Mesh &m = built_sphere();
	size_t covered = 0;
	for (const talus::Group &g : m.groups) {
		CHECK(g.first_cluster == covered && g.cluster_count > 0);
		covered += g.cluster_count;
		for (uint32_t c = g.first_cluster; c < g.first_cluster + g.cluster_count; ++c) {
			CHECK(m.clusters[c].parent_error == g.parent_error);
			CHECK(contains(g.bounds, m.clusters[c].bounds));
		}
	}
	CHECK(covered == m.clusters.size());
}

TEST_CASE(talus_walking_the_hierarchy_finds_the_same_cut) {
	const Mesh &m = built_sphere();
	std::printf("  %zu groups under %zu nodes, %u deep\n", m.groups.size(), m.nodes.size(), m.walk_levels());
	for (double share : CUT_SHARES) {
		const float threshold = float(share * largest_error(m));
		std::set<uint64_t> walked;
		walk(m, m.roots[0], threshold, walked);
		const std::set<uint32_t> flat = cut_by_every_cluster(m, threshold);
		CHECK(walked == std::set<uint64_t>(flat.begin(), flat.end()));
	}
}

TEST_CASE(talus_each_placement_stands_in_once) {
	const Mesh &m = built_discs();
	std::vector<int> seen(m.placements.size(), 0);
	for (const Cluster &c : m.clusters) {
		if (c.placement != talus::NO_PLACEMENT) {
			CHECK(c.triangle_count == 0 && c.brick_count == 0); // drawn by walking the part
			++seen[c.placement];
		}
	}
	CHECK(std::all_of(seen.begin(), seen.end(), [](int p_n) { return p_n == 1; }));
	CHECK(m.roots.size() == 1 && m.parts.size() == 1);
}

TEST_CASE(talus_placed_errors_never_shrink_upward) {
	for (const Cluster &c : built_discs().clusters) {
		if (c.parent_error == talus::ROOT_PARENT_ERROR) {
			continue;
		}
		CHECK(c.parent_error >= c.lod_error);
		CHECK(contains(c.parent_lod_bounds, c.lod_bounds));
	}
}

TEST_CASE(talus_walking_at_no_error_reaches_every_placed_part_at_full_detail) {
	const Mesh &m = built_discs();
	std::set<uint64_t> walked;
	walk(m, m.roots[0], 0.0f, walked);
	size_t triangles = 0;
	for (uint64_t key : walked) {
		const Cluster &c = m.clusters[uint32_t(key % PLACED_KEY)];
		CHECK(c.level == 0 && key >= PLACED_KEY);
		triangles += c.triangle_count;
	}
	CHECK(triangles == m.placements.size() * disc().indices.size() / 3);
}

TEST_CASE(talus_rays_hit_what_they_should) {
	// a unit triangle in z = 0, placed 5 m up the x axis
	Geometry g;
	g.positions = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
	g.normals = { 0, 0, 1, 0, 0, 1, 0, 0, 1 };
	g.indices = { 0, 1, 2 };
	talus::RayScene scene;
	const float moved[12] = { 1, 0, 0, 5, 0, 1, 0, 0, 0, 0, 1, 0 };
	scene.add_instance(scene.add_triangles(g), moved);
	scene.build();
	talus::Ray down = { { 5.25f, 0.25f, 2.0f }, { 0, 0, -1 }, 0.0f, 10.0f };
	talus::Hit hit;
	CHECK(scene.intersect(down, hit));
	CHECK(std::fabs(hit.t - 2.0f) < 1e-5f);
	float n[3];
	scene.hit_normal(hit, n);
	CHECK(std::fabs(n[2] - 1.0f) < 1e-5f);
	talus::Ray beside = { { 0.25f, 0.25f, 2.0f }, { 0, 0, -1 }, 0.0f, 10.0f }; // where the triangle was before it moved
	CHECK(!scene.intersect(beside, hit));
	talus::Ray short_ray = { { 5.25f, 0.25f, 2.0f }, { 0, 0, -1 }, 0.0f, 1.5f }; // stops above it
	CHECK(!scene.intersect(short_ray, hit));
}

TEST_CASE(talus_voxels_of_a_plate_lie_on_it_facing_across) {
	// a 1 m square plate, tilted: y = PLATE_Y_M + PLATE_SLOPE * (x + z). A
	// plate square to the axes is lost by the 26-separating voxelizer (its
	// side projections have edges of no length).
	constexpr float SIZE_M = 0.1f;
	constexpr float PLATE_Y_M = 0.03f;
	constexpr float PLATE_SLOPE = 0.2f;
	const auto y = [](float p_x, float p_z) { return PLATE_Y_M + PLATE_SLOPE * (p_x + p_z); };
	const float len = std::sqrt(1.0f + 2.0f * PLATE_SLOPE * PLATE_SLOPE);
	const float n[3] = { -PLATE_SLOPE / len, 1.0f / len, -PLATE_SLOPE / len };
	Geometry plate;
	plate.positions = { 0, y(0, 0), 0, 1, y(1, 0), 0, 1, y(1, 1), 1, 0, y(0, 1), 1 };
	for (int v = 0; v < 4; ++v) {
		plate.normals.insert(plate.normals.end(), n, n + 3);
	}
	plate.indices = { 0, 2, 1, 0, 3, 2 };
	const std::vector<float> &positions = plate.positions;
	const std::vector<uint32_t> &indices = plate.indices;
	talus::RayScene scene;
	const float identity[12] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0 };
	scene.add_instance(scene.add_triangles(plate), identity);
	scene.build();
	talus::VoxelSource source;
	for (size_t t = 0; t < indices.size(); t += 3) {
		std::array<float, 9> tri;
		for (int k = 0; k < 3; ++k) {
			std::copy_n(&positions[3 * indices[t + k]], 3, &tri[3 * k]);
		}
		source.triangles.push_back(tri);
	}
	const talus::VoxelResult r = talus::voxelize(source, SIZE_M, scene);
	std::vector<std::array<float, 6>> boxes;
	talus::brick_voxel_boxes(r.bricks.data(), r.bricks.size(), SIZE_M, boxes);
	std::printf("  %zu voxels in %zu bricks, %zu dropped\n", boxes.size(), r.bricks.size(), r.dropped.size());
	// more than the single voxel a lost surface leaves
	CHECK(boxes.size() > 10);
	CHECK(boxes.size() == r.voxels.size());
	for (const std::array<float, 6> &b : boxes) {
		CHECK(std::fabs(b[1] - y(b[0], b[2])) <= SIZE_M);
	}
	for (const talus::VoxelAttributes &v : r.voxels) {
		CHECK(std::fabs(v.normal[0] * n[0] + v.normal[1] * n[1] + v.normal[2] * n[2]) > 0.95f);
	}
}

// A unit square card in z = 0, its UV its x and y; its mask (when given)
// covers only where u < 0.5.
Geometry half_masked_card(bool p_masked) {
	Geometry g;
	g.positions = { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0 };
	g.normals = { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 };
	g.indices = { 0, 1, 2, 0, 2, 3 };
	for (int v = 0; v < 4; ++v) {
		VertexAttributes a;
		a.uv[0] = g.positions[3 * v];
		a.uv[1] = g.positions[3 * v + 1];
		g.attributes.push_back(a);
	}
	if (p_masked) {
		auto mask = std::make_shared<talus::AlphaMask>();
		mask->width = 2; // left texel opaque, right one clear
		mask->height = 1;
		mask->alpha = { 255, 0 };
		g.mask = mask;
	}
	return g;
}

TEST_CASE(talus_a_ray_hits_a_cards_attributes_and_passes_its_cut_out_part) {
	const Geometry card = half_masked_card(true);
	talus::RayScene scene;
	const float identity[12] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0 };
	scene.add_instance(scene.add_triangles(card), identity);
	scene.build();
	// down onto the opaque half at uv (0.25, 0.75): hit, and its uv there
	talus::Ray opaque = { { 0.25f, 0.75f, 1.0f }, { 0, 0, -1 }, 0.0f, 10.0f };
	talus::Hit hit;
	CHECK(scene.intersect(opaque, hit));
	const VertexAttributes a = scene.hit_attributes(hit);
	CHECK(std::fabs(a.uv[0] - 0.25f) < 1e-5f && std::fabs(a.uv[1] - 0.75f) < 1e-5f);
	// down onto the clear half: the ray goes through
	talus::Ray clear = { { 0.75f, 0.5f, 1.0f }, { 0, 0, -1 }, 0.0f, 10.0f };
	CHECK(!scene.intersect(clear, hit));
}

TEST_CASE(talus_full_detail_keeps_every_vertex_attribute) {
	std::string error;
	const Geometry card = half_masked_card(false);
	const Mesh m = talus::build(card, error);
	CHECK(error.empty());
	CHECK(m.attributes.size() == m.vertex_count());
	// every full-detail vertex's uv is its own x and y, as the card's are
	for (size_t v = 0; v < m.vertex_count(); ++v) {
		CHECK(m.attributes[v].uv[0] == m.positions[3 * v] && m.attributes[v].uv[1] == m.positions[3 * v + 1]);
	}
}

TEST_CASE(talus_placed_discs_turn_to_voxels_at_coarse_levels) {
	const Mesh &m = built_discs();
	size_t voxel_clusters = 0;
	for (const Cluster &c : m.clusters) {
		if (c.brick_count == 0) {
			continue;
		}
		++voxel_clusters;
		CHECK(c.triangle_count == 0 && c.brick_count <= talus::MAX_CLUSTER_TRIANGLES);
		CHECK(c.lod_error > 0.0f);
		for (uint32_t b = c.brick_offset; b < c.brick_offset + c.brick_count; ++b) {
			CHECK(m.bricks[b].mask != 0);
			CHECK(m.bricks[b].first_voxel + std::popcount(m.bricks[b].mask) <= m.voxels.size());
		}
	}
	std::printf("  %zu of %zu clusters are voxels, %zu bricks\n", voxel_clusters, m.clusters.size(), m.bricks.size());
	CHECK(voxel_clusters > 0);
}

TEST_CASE(talus_a_far_cut_draws_voxels_and_walks_no_placed_disc) {
	const Mesh &m = built_discs();
	std::set<uint64_t> walked;
	// where the finest voxel clusters are first fine enough: far beyond any disc
	float finest_voxel_error_m = FLT_MAX;
	for (const Cluster &c : m.clusters) {
		finest_voxel_error_m = c.brick_count > 0 ? std::min(finest_voxel_error_m, c.lod_error) : finest_voxel_error_m;
	}
	walk(m, m.roots[0], finest_voxel_error_m, walked);
	size_t voxels = 0;
	for (uint64_t key : walked) {
		CHECK(key < PLACED_KEY);
		voxels += m.clusters[uint32_t(key % PLACED_KEY)].brick_count > 0 ? 1 : 0;
	}
	CHECK(voxels > 0);
}

TEST_CASE(talus_file_round_trips) {
	// the sphere, its materials named as a game would (one Godot resource each)
	Mesh m = built_sphere();
	m.material_names.assign(m.materials.size(), "res://materials/stone.tres");
	const std::string path = temp_path("round_trip");
	std::string error;
	CHECK(talus::save(m, path, error));
	Mesh back;
	CHECK(talus::load(path, back, error));
	CHECK(back.positions == m.positions && back.normals == m.normals);
	CHECK(back.cluster_vertices == m.cluster_vertices && back.triangles == m.triangles);
	CHECK(back.clusters.size() == m.clusters.size());
	CHECK(std::memcmp(back.clusters.data(), m.clusters.data(), m.clusters.size() * sizeof(Cluster)) == 0);
	CHECK(back.groups.size() == m.groups.size() && back.nodes.size() == m.nodes.size());
	CHECK(std::memcmp(back.groups.data(), m.groups.data(), m.groups.size() * sizeof(talus::Group)) == 0);
	CHECK(std::memcmp(back.nodes.data(), m.nodes.data(), m.nodes.size() * sizeof(talus::Node)) == 0);
	CHECK(back.bricks.size() == m.bricks.size() && back.voxels.size() == m.voxels.size());
	CHECK(back.attributes.size() == m.attributes.size());
	CHECK(back.material_names == m.material_names);
	std::remove(path.c_str());
}

TEST_CASE(talus_load_rejects_a_truncated_file) {
	const std::string path = temp_path("truncated");
	std::string error;
	CHECK(talus::save(built_sphere(), path, error));
	std::ifstream in(path, std::ios::binary);
	std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	in.close();
	std::ofstream(path, std::ios::binary).write(bytes.data(), std::streamsize(bytes.size() / 2));
	Mesh back;
	CHECK(!talus::load(path, back, error));
	CHECK(!error.empty());
	std::remove(path.c_str());
}

TEST_CASE(talus_load_rejects_a_triangle_past_its_cluster) {
	Mesh m = built_sphere();
	m.triangles[m.clusters[0].triangle_offset] = 0xfe; // local vertex 254: past any small cluster
	m.clusters[0].vertex_count = 3;
	const std::string path = temp_path("bad_triangle");
	std::string error;
	CHECK(talus::save(m, path, error));
	Mesh back;
	CHECK(!talus::load(path, back, error));
	CHECK(error.find("triangle") != std::string::npos);
	std::remove(path.c_str());
}

TEST_CASE(talus_load_rejects_a_node_pointing_back_up) {
	Mesh m = built_sphere();
	m.nodes[0].first = 0; // the root its own child: a walk that never ends
	const std::string path = temp_path("bad_node");
	std::string error;
	CHECK(talus::save(m, path, error));
	Mesh back;
	CHECK(!talus::load(path, back, error));
	CHECK(error.find("node") != std::string::npos);
	std::remove(path.c_str());
}

TEST_CASE(talus_build_rejects_an_index_past_the_vertices) {
	Geometry in = sphere();
	in.indices[0] = uint32_t(in.positions.size() / 3);
	std::string error;
	const Mesh m = talus::build(in, error);
	CHECK(m.clusters.empty());
	CHECK(!error.empty());
}

TEST_CASE(talus_joined_meshes_keep_their_own_cuts) {
	// the sphere, then the discs: each walked from its own range at the same
	// thresholds as alone finds as much
	const talus::JoinedMesh joined = talus::join({ built_sphere(), built_discs() });
	CHECK(joined.ranges.size() == 2);
	const Mesh *alone[] = { &built_sphere(), &built_discs() };
	for (size_t k = 0; k < 2; ++k) {
		const talus::MeshRange &range = joined.ranges[k];
		CHECK(range.root_count == alone[k]->roots.size());
		for (double share : CUT_SHARES) {
			const float threshold = float(share * largest_error(*alone[k]));
			std::set<uint64_t> own, in_joined;
			for (uint32_t r = 0; r < range.root_count; ++r) {
				walk(*alone[k], alone[k]->roots[r], threshold, own);
				walk(joined.mesh, joined.mesh.roots[range.first_root + r], threshold, in_joined);
			}
			CHECK(!own.empty() && own.size() == in_joined.size());
			CHECK(in_joined.size() <= range.clusters); // the lists' size holds any cut
		}
	}
	CHECK(joined.ranges[0].placed == 0 && joined.ranges[1].placed == built_discs().placements.size());
}

TEST_CASE(talus_joined_meshes_share_a_material_of_one_name) {
	Mesh stone = built_sphere(), same_stone = built_sphere(), moss = built_sphere();
	stone.material_names = same_stone.material_names = { "res://stone.tres" };
	moss.material_names = { "res://moss.tres" };
	const talus::JoinedMesh joined = talus::join({ stone, same_stone, moss });
	CHECK(joined.mesh.materials.size() == 2);
	CHECK(joined.ranges[0].materials == joined.ranges[1].materials);
	CHECK(joined.ranges[2].materials == std::vector<uint32_t>{ 1 });
	CHECK(joined.mesh.clusters.back().material == 1); // moss is last
}

TEST_CASE(talus_joining_an_empty_mesh_keeps_the_others_places) {
	const talus::JoinedMesh joined = talus::join({ Mesh(), built_sphere() });
	CHECK(joined.ranges.size() == 2);
	CHECK(joined.ranges[0].root_count == 0 && joined.ranges[1].root_count == 1);
	CHECK(joined.ranges[1].first_root == 0);
}

} // namespace regolith::test
