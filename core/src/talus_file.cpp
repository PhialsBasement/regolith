// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/talus.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <type_traits>

// .rgt, little endian: a header of fifteen u32 (magic, version, then the
// counts of the arrays below), then positions, normals, vertex attributes,
// cluster vertices, triangles, clusters, groups, nodes, roots, parts,
// placements, materials, bricks and voxels, packed as in memory; then the
// material names, each ended by a zero byte (none, or one per material).
namespace regolith::talus {

namespace {

constexpr uint32_t MAGIC = 0x4c544752; // "RGTL"
constexpr uint32_t VERSION = 5;

static_assert(std::endian::native == std::endian::little, ".rgt is read and written as it sits in memory");
static_assert(std::is_trivially_copyable_v<Cluster> && sizeof(Cluster) == 92, "Cluster is stored packed");
static_assert(std::is_trivially_copyable_v<Brick> && sizeof(Brick) == 24, "Brick is stored packed");
static_assert(std::is_trivially_copyable_v<VoxelAttributes> && sizeof(VoxelAttributes) == 48, "VoxelAttributes is stored packed");
static_assert(std::is_trivially_copyable_v<VertexAttributes> && sizeof(VertexAttributes) == 48, "VertexAttributes is stored packed");
static_assert(std::is_trivially_copyable_v<Placement> && sizeof(Placement) == 56, "Placement is stored packed");
static_assert(std::is_trivially_copyable_v<Material> && sizeof(Material) == 32, "Material is stored packed");
static_assert(std::is_trivially_copyable_v<Group> && sizeof(Group) == 44, "Group is stored packed");
static_assert(std::is_trivially_copyable_v<Node> && sizeof(Node) == 48, "Node is stored packed");

struct Header {
	uint32_t magic = MAGIC;
	uint32_t version = VERSION;
	uint32_t vertex_count = 0;
	uint32_t cluster_vertex_count = 0;
	uint32_t triangle_count = 0;
	uint32_t cluster_count = 0;
	uint32_t group_count = 0;
	uint32_t node_count = 0;
	uint32_t root_count = 0;
	uint32_t part_count = 0;
	uint32_t placement_count = 0;
	uint32_t material_count = 0;
	uint32_t brick_count = 0;
	uint32_t voxel_count = 0;
	uint32_t name_bytes = 0; // of the material names, with their ends
};

uint64_t body_size(const Header &p_h) {
	return uint64_t(p_h.vertex_count) * (6 * sizeof(float) + sizeof(VertexAttributes)) + uint64_t(p_h.cluster_vertex_count) * sizeof(uint32_t) +
			uint64_t(p_h.triangle_count) * sizeof(uint32_t) + uint64_t(p_h.cluster_count) * sizeof(Cluster) +
			uint64_t(p_h.group_count) * sizeof(Group) + uint64_t(p_h.node_count) * sizeof(Node) +
			(uint64_t(p_h.root_count) + p_h.part_count) * sizeof(uint32_t) + uint64_t(p_h.placement_count) * sizeof(Placement) +
			uint64_t(p_h.material_count) * sizeof(Material) + uint64_t(p_h.brick_count) * sizeof(Brick) +
			uint64_t(p_h.voxel_count) * sizeof(VoxelAttributes) + p_h.name_bytes;
}

// p_names, each ended by a zero byte
std::string joined_names(const std::vector<std::string> &p_names) {
	std::string out;
	for (const std::string &n : p_names) {
		out += n;
		out += '\0';
	}
	return out;
}

// p_bytes split at its zero bytes; false unless it ends with one
bool split_names(const std::string &p_bytes, std::vector<std::string> &r_names) {
	if (!p_bytes.empty() && p_bytes.back() != '\0') {
		return false;
	}
	size_t from = 0;
	for (size_t end = p_bytes.find('\0'); end != std::string::npos; end = p_bytes.find('\0', from)) {
		r_names.push_back(p_bytes.substr(from, end - from));
		from = end + 1;
	}
	return true;
}

bool finite_all(const float *p_values, size_t p_count) {
	return std::all_of(p_values, p_values + p_count, [](float p_x) { return std::isfinite(p_x); });
}

bool finite_attributes(const VertexAttributes &p_a) {
	return finite_all(p_a.tangent, 4) && finite_all(p_a.uv, 2) && finite_all(p_a.uv2, 2) && finite_all(p_a.color, 4);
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
	if (p_c.material >= p_mesh.materials.size()) {
		return "a cluster's material is out of range";
	}
	if (uint64_t(p_c.brick_offset) + p_c.brick_count > p_mesh.bricks.size() || p_c.brick_count > MAX_CLUSTER_TRIANGLES ||
			(p_c.brick_count > 0 && p_c.triangle_count > 0)) {
		return "a cluster's bricks are out of range, or it has bricks and triangles";
	}
	const bool placed = p_c.placement != NO_PLACEMENT;
	if (placed && p_c.placement >= p_mesh.placements.size()) {
		return "a placement cluster is out of range";
	}
	const bool spheres = finite_sphere(p_c.bounds) && finite_sphere(p_c.lod_bounds) && finite_sphere(p_c.parent_lod_bounds);
	if (!spheres || !std::isfinite(p_c.lod_error) || !std::isfinite(p_c.parent_error) || p_c.lod_error < 0.0f) {
		return "a cluster's bounds or errors are not finite";
	}
	return "";
}

// The groups cover the clusters exactly, in order; "" when they do.
std::string check_groups(const Mesh &p_mesh) {
	uint64_t next = 0;
	for (const Group &g : p_mesh.groups) {
		if (g.first_cluster != next || g.cluster_count == 0) {
			return "the groups don't cover the clusters exactly";
		}
		if (!finite_sphere(g.bounds) || !finite_sphere(g.lod_bounds) || !std::isfinite(g.parent_error)) {
			return "a group's bounds or error are not finite";
		}
		next += g.cluster_count;
	}
	return next == p_mesh.clusters.size() ? "" : "the groups don't cover the clusters exactly";
}

// Every node's children come after it and inside the arrays, so walking
// down always ends; "" when they do.
std::string check_nodes(const Mesh &p_mesh) {
	if (p_mesh.nodes.empty() != p_mesh.groups.empty()) {
		return "groups without nodes, or nodes without groups";
	}
	for (size_t i = 0; i < p_mesh.nodes.size(); ++i) {
		const Node &n = p_mesh.nodes[i];
		const uint64_t end = uint64_t(n.first) + n.count;
		const bool inside = n.leaf ? end <= p_mesh.groups.size() : (n.first > i && end <= p_mesh.nodes.size());
		if (n.count == 0 || n.leaf > 1 || !inside) {
			return "a node's children are out of order or out of range";
		}
		if (!finite_sphere(n.bounds) || !finite_sphere(n.lod_bounds) || !std::isfinite(n.max_parent_error)) {
			return "a node's bounds or error are not finite";
		}
	}
	return "";
}

// Every brick's voxels inside the voxel array, every voxel finite; "" when they are.
std::string check_voxels(const Mesh &p_mesh) {
	for (const Brick &b : p_mesh.bricks) {
		if (b.mask == 0 || uint64_t(b.first_voxel) + std::popcount(b.mask) > p_mesh.voxels.size()) {
			return "a brick is empty or its voxels are out of range";
		}
	}
	for (const VoxelAttributes &v : p_mesh.voxels) {
		const bool finite = finite_all(v.normal, 3) && finite_all(v.uv, 2) && finite_all(v.uv2, 2) && finite_all(v.color, 4);
		if (!finite || !(v.spread >= 0.0f && v.spread <= 1.0f)) {
			return "a voxel's attributes are invalid";
		}
	}
	return "";
}

// Roots, parts, placements and materials inside their arrays; "" when they are.
std::string check_parts(const Mesh &p_mesh) {
	if (p_mesh.roots.empty()) {
		return "no root to draw";
	}
	for (const std::vector<uint32_t> *list : { &p_mesh.roots, &p_mesh.parts }) {
		for (uint32_t n : *list) {
			if (n >= p_mesh.nodes.size()) {
				return "a root or part node is out of range";
			}
		}
	}
	for (const Placement &p : p_mesh.placements) {
		const bool finite = std::all_of(p.rows, p.rows + 12, [](float p_x) { return std::isfinite(p_x); });
		if (p.part >= p_mesh.parts.size() || !finite || !std::isfinite(p.scale) || p.scale <= 0.0f) {
			return "a placement's part or transform is invalid";
		}
	}
	for (const Material &m : p_mesh.materials) {
		const bool finite = std::all_of(m.albedo, m.albedo + 4, [](float p_x) { return std::isfinite(p_x); });
		if (!finite || m.double_sided > 1 || m.voxelize > 1 || !(m.mask_threshold >= 0.0f && m.mask_threshold <= 1.0f)) {
			return "a material is invalid";
		}
	}
	if (!p_mesh.material_names.empty() && p_mesh.material_names.size() != p_mesh.materials.size()) {
		return "material names need one per material, or none";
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
	h.group_count = uint32_t(p_mesh.groups.size());
	h.node_count = uint32_t(p_mesh.nodes.size());
	h.root_count = uint32_t(p_mesh.roots.size());
	h.part_count = uint32_t(p_mesh.parts.size());
	h.placement_count = uint32_t(p_mesh.placements.size());
	h.material_count = uint32_t(p_mesh.materials.size());
	h.brick_count = uint32_t(p_mesh.bricks.size());
	h.voxel_count = uint32_t(p_mesh.voxels.size());
	const std::string names = joined_names(p_mesh.material_names);
	h.name_bytes = uint32_t(names.size());
	std::ofstream out(p_path, std::ios::binary);
	out.write(reinterpret_cast<const char *>(&h), sizeof(h));
	write_all(out, p_mesh.positions);
	write_all(out, p_mesh.normals);
	write_all(out, p_mesh.attributes);
	write_all(out, p_mesh.cluster_vertices);
	write_all(out, p_mesh.triangles);
	write_all(out, p_mesh.clusters);
	write_all(out, p_mesh.groups);
	write_all(out, p_mesh.nodes);
	write_all(out, p_mesh.roots);
	write_all(out, p_mesh.parts);
	write_all(out, p_mesh.placements);
	write_all(out, p_mesh.materials);
	write_all(out, p_mesh.bricks);
	write_all(out, p_mesh.voxels);
	out.write(names.data(), std::streamsize(names.size()));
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
	read_all(in, m.attributes, h.vertex_count);
	read_all(in, m.cluster_vertices, h.cluster_vertex_count);
	read_all(in, m.triangles, h.triangle_count);
	read_all(in, m.clusters, h.cluster_count);
	read_all(in, m.groups, h.group_count);
	read_all(in, m.nodes, h.node_count);
	read_all(in, m.roots, h.root_count);
	read_all(in, m.parts, h.part_count);
	read_all(in, m.placements, h.placement_count);
	read_all(in, m.materials, h.material_count);
	read_all(in, m.bricks, h.brick_count);
	read_all(in, m.voxels, h.voxel_count);
	std::string names(h.name_bytes, '\0');
	in.read(names.data(), std::streamsize(names.size()));
	if (!in) {
		r_error = "can't read " + p_path;
		return false;
	}
	if (!split_names(names, m.material_names)) {
		r_error = p_path + ": the material names are malformed";
		return false;
	}
	const auto finite = [](float p_x) { return std::isfinite(p_x); };
	if (!std::all_of(m.positions.begin(), m.positions.end(), finite) || !std::all_of(m.normals.begin(), m.normals.end(), finite) ||
			!std::all_of(m.attributes.begin(), m.attributes.end(), finite_attributes)) {
		r_error = p_path + ": a position, normal or attribute is not finite";
		return false;
	}
	for (const Cluster &c : m.clusters) {
		const std::string problem = check_cluster(m, c);
		if (!problem.empty()) {
			r_error = p_path + ": " + problem;
			return false;
		}
	}
	for (const std::string &problem : { check_parts(m), check_voxels(m), check_groups(m), check_nodes(m) }) {
		if (!problem.empty()) {
			r_error = p_path + ": " + problem;
			return false;
		}
	}
	r_mesh = std::move(m);
	return true;
}

} // namespace regolith::talus
