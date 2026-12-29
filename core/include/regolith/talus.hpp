// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// Talus: a mesh as a hierarchy of small triangle clusters at many levels
// of detail, from which a renderer picks, per frame, the coarsest clusters
// whose error is under a pixel. Built offline, stored as .rgt.
//
// One .rgt holds several hierarchies: roots, drawn at every instance, and
// parts, drawn only where a root's hierarchy places them (a tree's leaves:
// a few leaf shapes at many places, their coarse levels merged across
// leaves in the hierarchy that places them).
namespace regolith::talus {

constexpr uint32_t MAX_CLUSTER_TRIANGLES = 128;
// local vertex indices are 8 bits
constexpr uint32_t MAX_CLUSTER_VERTICES = 255;
// a root cluster has no coarser version: its parent error never passes
constexpr float ROOT_PARENT_ERROR = 3.0e38f;
// the hierarchy over groups: children per inner node, groups per leaf (a
// small part, such as a leaf, fits one node: placing it queues nothing more)
constexpr uint32_t NODE_CHILDREN = 4;
constexpr uint32_t LEAF_GROUPS = 8;
// a cluster that is geometry, not a placed part
constexpr uint32_t NO_PLACEMENT = 0xffffffffu;

struct Sphere {
	float x = 0.0f, y = 0.0f, z = 0.0f, r = 0.0f;
};

// A cluster is drawn when its own error looks small enough and its
// parent's does not. Every cluster made from one group shares lod_bounds
// and lod_error, and every cluster of a group shares its parent values,
// so a group is always swapped whole and no cracks open.
//
// A placement cluster stands for a placed part (an instanced child):
// wherever it, or anything finer, would be drawn, the part's own hierarchy
// is walked at the placement instead.
//
// A voxel cluster (voxel foliage) has bricks instead of triangles; its
// voxels are lod_error wide.
struct Cluster {
	uint32_t vertex_offset = 0; // into Mesh::cluster_vertices
	uint32_t vertex_count = 0;
	uint32_t triangle_offset = 0; // into Mesh::triangles
	uint32_t triangle_count = 0;
	Sphere bounds; // for culling
	Sphere lod_bounds;
	float lod_error = 0.0f; // m; 0 at full detail
	Sphere parent_lod_bounds;
	float parent_error = ROOT_PARENT_ERROR; // m
	uint32_t level = 0; // 0 is full detail
	uint32_t material = 0; // into Mesh::materials
	uint32_t placement = NO_PLACEMENT; // into Mesh::placements
	uint32_t brick_offset = 0; // into Mesh::bricks
	uint32_t brick_count = 0;
};

// 4x4x4 voxels of a voxel cluster, at a position counted in voxels from the
// cluster's frame origin; voxel (x, y, z) is bit x + 4y + 16z of mask, and
// the set bits' attributes follow each other from first_voxel.
struct Brick {
	int32_t position[3] = { 0, 0, 0 };
	uint32_t first_voxel = 0; // into Mesh::voxels
	uint64_t mask = 0;
};

// What a material reads at a vertex besides its position and normal.
struct VertexAttributes {
	float tangent[4] = { 1.0f, 0.0f, 0.0f, 1.0f }; // xyz unit, w the binormal's sign
	float uv[2] = { 0.0f, 0.0f };
	float uv2[2] = { 0.0f, 0.0f };
	float color[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
};

// A voxel's normal distribution, fitted (SGGX): its axis, and how it spreads
// about it (0.5: a sphere of normals; toward 0 a surface, toward 1 fibres);
// and the material's inputs copied from the triangle a ray hit.
struct VoxelAttributes {
	float normal[3] = { 0.0f, 0.0f, 1.0f };
	float spread = 0.5f;
	float uv[2] = { 0.0f, 0.0f };
	float uv2[2] = { 0.0f, 0.0f };
	float color[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
};

// The clusters made coarser together, sharing their parent's sphere and
// error (roots: never made coarser). Its clusters are contiguous.
struct Group {
	uint32_t first_cluster = 0;
	uint32_t cluster_count = 0;
	Sphere bounds; // around its clusters' bounds
	Sphere lod_bounds; // its clusters' parent_lod_bounds
	float parent_error = ROOT_PARENT_ERROR;
};

// A node of a hierarchy over groups. Nothing below a node is drawn when
// its largest parent error looks small enough.
struct Node {
	Sphere bounds; // around every group below
	Sphere lod_bounds; // around every group's lod_bounds below
	float max_parent_error = 0.0f;
	uint32_t first = 0; // its first child node, or for a leaf its first group
	uint32_t count = 0;
	uint32_t leaf = 0;
};

// A part placed in its parent hierarchy's frame.
struct Placement {
	float rows[12] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0 }; // part to parent, a 3x4
	uint32_t part = 0; // into Mesh::parts: the part's root node
	float scale = 1.0f; // the largest axis scale of rows
};

struct Material {
	float albedo[4] = { 0.5f, 0.5f, 0.5f, 1.0f }; // linear
	uint32_t double_sided = 0;
	// coarse levels may become voxels (shape preserving, for foliage)
	uint32_t voxelize = 0;
	// masked (alpha tested where above 0): drawn only where its mask's alpha reaches this
	float mask_threshold = 0.0f;
	uint32_t pad = 0;
};

struct Mesh {
	std::vector<float> positions; // xyz per vertex, m
	std::vector<float> normals; // xyz per vertex, unit
	std::vector<VertexAttributes> attributes; // one per vertex
	// each cluster's vertices, as indices into positions
	std::vector<uint32_t> cluster_vertices;
	// one per triangle: three local vertex indices, 8 bits each
	std::vector<uint32_t> triangles;
	std::vector<Cluster> clusters;
	std::vector<Group> groups;
	std::vector<Node> nodes;
	std::vector<uint32_t> roots; // root nodes drawn at every instance
	std::vector<uint32_t> parts; // root nodes drawn only where placed
	std::vector<Placement> placements;
	std::vector<Material> materials;
	// what each material is where it is drawn (a Godot resource path), or none
	std::vector<std::string> material_names;
	std::vector<Brick> bricks;
	std::vector<VoxelAttributes> voxels;

	size_t vertex_count() const { return positions.size() / 3; }
	// levels of nodes a walk from the roots passes, through placements into parts
	uint32_t walk_levels() const;
};

// A masked material's mask, as the bake sees it: alpha per texel, sampled
// at UV (wrapping), the surface there where it reaches threshold.
struct AlphaMask {
	int width = 0, height = 0;
	std::vector<uint8_t> alpha; // width x height, row by row
	float threshold = 0.5f;

	bool covers(const float p_uv[2]) const;
};

// An indexed triangle mesh: positions and normals xyz per vertex, and
// optionally the other material inputs (attributes, one per vertex).
struct Geometry {
	std::vector<float> positions, normals;
	std::vector<VertexAttributes> attributes;
	std::vector<uint32_t> indices;
	uint32_t material = 0;
	// coarse levels may become voxels where they are closer than triangles
	bool voxelize = false;
	// masked: voxels are sampled only where it covers
	std::shared_ptr<const AlphaMask> mask;
};

// The hierarchy over p_geometry, as one root. Empty, with r_error set, on bad input.
Mesh build(const Geometry &p_geometry, std::string &r_error);
// Each part's own hierarchy, and one root over all p_placements whose
// coarse levels merge the placed parts. Empty, with r_error set, on bad input.
Mesh build_placed(const std::vector<Geometry> &p_parts, const std::vector<Placement> &p_placements, std::string &r_error);
// p_meshes in one, in order: their roots, parts and placements kept apart.
Mesh combine(std::vector<Mesh> &&p_meshes);

// One of the meshes joined into a JoinedMesh: where its instances start,
// and the most one of them can ask of the walk's lists.
struct MeshRange {
	uint32_t first_root = 0, root_count = 0; // into Mesh::roots
	float radius = 0.0f; // m, its frame: the farthest it reaches from its origin
	uint32_t clusters = 0; // geometry clusters below it, its parts' at each placement
	uint32_t items = 0; // nodes, groups and clusters below it, counted the same way
	uint32_t placed = 0; // parts it places
	std::vector<uint32_t> materials; // those it draws with, into Mesh::materials
};

// Meshes drawn by one renderer, an instance naming its own by its place in ranges.
struct JoinedMesh {
	Mesh mesh;
	std::vector<MeshRange> ranges; // one per mesh joined; an empty mesh's has no roots
};
// p_meshes in one; a named material several of them share is kept once.
JoinedMesh join(std::vector<Mesh> &&p_meshes);

// .rgt files. load validates every count, offset and index; false, with
// r_error set, on anything malformed.
bool save(const Mesh &p_mesh, const std::string &p_path, std::string &r_error);
bool load(const std::string &p_path, Mesh &r_mesh, std::string &r_error);

} // namespace regolith::talus
