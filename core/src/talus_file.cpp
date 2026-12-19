// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/talus.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <type_traits>

// .rgt, little endian: a header of six u32 (magic, version, then the
// vertex, cluster vertex, triangle and cluster counts), then positions,
// normals, cluster vertices, triangles and clusters, packed as in memory.
namespace regolith::talus {

namespace {

constexpr uint32_t MAGIC = 0x4c544752; // "RGTL"
constexpr uint32_t VERSION = 1;

static_assert(std::endian::native == std::endian::little, ".rgt is read and written as it sits in memory");
static_assert(std::is_trivially_copyable_v<Cluster> && sizeof(Cluster) == 76, "Cluster is stored packed");

struct Header {
	uint32_t magic = MAGIC;
	uint32_t version = VERSION;
	uint32_t vertex_count = 0;
	uint32_t cluster_vertex_count = 0;
	uint32_t triangle_count = 0;
	uint32_t cluster_count = 0;
};

uint64_t body_size(const Header &p_h) {
	return uint64_t(p_h.vertex_count) * 6 * sizeof(float) + uint64_t(p_h.cluster_vertex_count) * sizeof(uint32_t) +
			uint64_t(p_h.triangle_count) * sizeof(uint32_t) + uint64_t(p_h.cluster_count) * sizeof(Cluster);
}

template <typename T>
void write_all(std::ofstream &p_out, const std::vector<T> &p_v) {
	p_out.write(reinterpret_cast<const char *>(p_v.data()), std::streamsize(p_v.size() * sizeof(T)));
}

template <typename T>
void read_all(std::ifstream &p_in, std::vector<T> &r_v, size_t p_count) {
	r_v.resize(p_count);
	p_in.read(reinterpret_cast<char *>(r_v.data()), std::streamsize(p_count * sizeof(T)));
}

bool finite_sphere(const Sphere &p_s) {
	return std::isfinite(p_s.x) && std::isfinite(p_s.y) && std::isfinite(p_s.z) && std::isfinite(p_s.r) && p_s.r >= 0.0f;
}

// Every offset, count and index inside its array; "" when it is.
std::string check_cluster(const Mesh &p_mesh, const Cluster &p_c) {
	if (p_c.vertex_count > MAX_CLUSTER_VERTICES || p_c.triangle_count > MAX_CLUSTER_TRIANGLES) {
		return "a cluster is larger than the format allows";
	}
	if (uint64_t(p_c.vertex_offset) + p_c.vertex_count > p_mesh.cluster_vertices.size() ||
			uint64_t(p_c.triangle_offset) + p_c.triangle_count > p_mesh.triangles.size()) {
		return "a cluster reaches past its arrays";
	}
	for (uint32_t i = 0; i < p_c.vertex_count; ++i) {
		if (p_mesh.cluster_vertices[p_c.vertex_offset + i] >= p_mesh.vertex_count()) {
			return "a cluster vertex points past the last vertex";
		}
	}
	for (uint32_t t = 0; t < p_c.triangle_count; ++t) {
		const uint32_t tri = p_mesh.triangles[p_c.triangle_offset + t];
		const uint32_t highest = std::max({ tri & 0xff, (tri >> 8) & 0xff, (tri >> 16) & 0xff });
		if (highest >= p_c.vertex_count || (tri >> 24) != 0) {
			return "a triangle points past its cluster's vertices";
		}
	}
	const bool spheres = finite_sphere(p_c.bounds) && finite_sphere(p_c.lod_bounds) && finite_sphere(p_c.parent_lod_bounds);
	if (!spheres || !std::isfinite(p_c.lod_error) || !std::isfinite(p_c.parent_error) || p_c.lod_error < 0.0f) {
		return "a cluster's bounds or errors are not finite";
	}
	return "";
}

} // namespace

bool save(const Mesh &p_mesh, const std::string &p_path, std::string &r_error) {
	Header h;
	h.vertex_count = uint32_t(p_mesh.vertex_count());
	h.cluster_vertex_count = uint32_t(p_mesh.cluster_vertices.size());
	h.triangle_count = uint32_t(p_mesh.triangles.size());
	h.cluster_count = uint32_t(p_mesh.clusters.size());
	std::ofstream out(p_path, std::ios::binary);
	out.write(reinterpret_cast<const char *>(&h), sizeof(h));
	write_all(out, p_mesh.positions);
	write_all(out, p_mesh.normals);
	write_all(out, p_mesh.cluster_vertices);
	write_all(out, p_mesh.triangles);
	write_all(out, p_mesh.clusters);
	if (!out) {
		r_error = "can't write " + p_path;
		return false;
	}
	return true;
}

bool load(const std::string &p_path, Mesh &r_mesh, std::string &r_error) {
	std::ifstream in(p_path, std::ios::binary | std::ios::ate);
	if (!in) {
		r_error = "can't open " + p_path;
		return false;
	}
	const uint64_t file_size = uint64_t(in.tellg());
	in.seekg(0);
	Header h;
	in.read(reinterpret_cast<char *>(&h), sizeof(h));
	if (!in || h.magic != MAGIC || h.version != VERSION) {
		r_error = p_path + " is not a version " + std::to_string(VERSION) + " .rgt file";
		return false;
	}
	// the counts must match the file before anything is allocated from them
	if (file_size != sizeof(h) + body_size(h)) {
		r_error = p_path + " is truncated or has trailing data";
		return false;
	}
	Mesh m;
	read_all(in, m.positions, size_t(h.vertex_count) * 3);
	read_all(in, m.normals, size_t(h.vertex_count) * 3);
	read_all(in, m.cluster_vertices, h.cluster_vertex_count);
	read_all(in, m.triangles, h.triangle_count);
	read_all(in, m.clusters, h.cluster_count);
	if (!in) {
		r_error = "can't read " + p_path;
		return false;
	}
	const auto finite = [](float p_x) { return std::isfinite(p_x); };
	if (!std::all_of(m.positions.begin(), m.positions.end(), finite) || !std::all_of(m.normals.begin(), m.normals.end(), finite)) {
		r_error = p_path + ": a position or normal is not finite";
		return false;
	}
	for (const Cluster &c : m.clusters) {
		const std::string problem = check_cluster(m, c);
		if (!problem.empty()) {
			r_error = p_path + ": " + problem;
			return false;
		}
	}
	r_mesh = std::move(m);
	return true;
}

} // namespace regolith::talus
