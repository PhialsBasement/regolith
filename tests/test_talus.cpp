// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <fstream>
#include <map>
#include <numbers>
#include <utility>

#include <meshoptimizer.h>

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

struct Input {
	std::vector<float> positions, normals;
	std::vector<uint32_t> indices;
};

Input sphere() {
	Input in;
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
		const Input in = sphere();
		std::string error;
		Mesh m = talus::build(in.positions, in.normals, in.indices, error);
		CHECK(error.empty());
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
	float largest_error = 0.0f;
	for (const Cluster &c : m.clusters) {
		largest_error = std::max(largest_error, c.lod_error);
	}
	CHECK(largest_error > 0.0f);
	for (double share : CUT_SHARES) {
		const size_t open = open_edges_at(m, float(share * largest_error));
		if (open != 0) {
			std::printf("  cut at %.0f%% of the largest error: %zu open edges\n", share * 100.0, open);
		}
		CHECK(open == 0);
	}
}

TEST_CASE(talus_file_round_trips) {
	const Mesh &m = built_sphere();
	const std::string path = temp_path("round_trip");
	std::string error;
	CHECK(talus::save(m, path, error));
	Mesh back;
	CHECK(talus::load(path, back, error));
	CHECK(back.positions == m.positions && back.normals == m.normals);
	CHECK(back.cluster_vertices == m.cluster_vertices && back.triangles == m.triangles);
	CHECK(back.clusters.size() == m.clusters.size());
	CHECK(std::memcmp(back.clusters.data(), m.clusters.data(), m.clusters.size() * sizeof(Cluster)) == 0);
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

TEST_CASE(talus_build_rejects_an_index_past_the_vertices) {
	Input in = sphere();
	in.indices[0] = uint32_t(in.positions.size() / 3);
	std::string error;
	const Mesh m = talus::build(in.positions, in.normals, in.indices, error);
	CHECK(m.clusters.empty());
	CHECK(!error.empty());
}

} // namespace regolith::test
