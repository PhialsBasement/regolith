// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Talus: a mesh as a hierarchy of small triangle clusters at many levels
// of detail, from which a renderer picks, per frame, the coarsest clusters
// whose error is under a pixel. Built offline, stored as .rgt.
namespace regolith::talus {

constexpr uint32_t MAX_CLUSTER_TRIANGLES = 128;
// local vertex indices are 8 bits
constexpr uint32_t MAX_CLUSTER_VERTICES = 255;
// a root cluster has no coarser version: its parent error never passes
constexpr float ROOT_PARENT_ERROR = 3.0e38f;

struct Sphere {
	float x = 0.0f, y = 0.0f, z = 0.0f, r = 0.0f;
};

// A cluster is drawn when its own error looks small enough and its
// parent's does not. Every cluster made from one group shares lod_bounds
// and lod_error, and every cluster of a group shares its parent values,
// so a group is always swapped whole and no cracks open.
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
};

struct Mesh {
	std::vector<float> positions; // xyz per vertex, m
	std::vector<float> normals; // xyz per vertex, unit
	// each cluster's vertices, as indices into positions
	std::vector<uint32_t> cluster_vertices;
	// one per triangle: three local vertex indices, 8 bits each
	std::vector<uint32_t> triangles;
	std::vector<Cluster> clusters;

	size_t vertex_count() const { return positions.size() / 3; }
};

// The hierarchy over an indexed triangle mesh (positions and normals xyz
// per vertex). Empty, with r_error set, on bad input.
Mesh build(const std::vector<float> &p_positions, const std::vector<float> &p_normals,
		const std::vector<uint32_t> &p_indices, std::string &r_error);

// .rgt files. load validates every count and offset; false, with
// r_error set, on anything malformed.
bool save(const Mesh &p_mesh, const std::string &p_path, std::string &r_error);
bool load(const std::string &p_path, Mesh &r_mesh, std::string &r_error);

} // namespace regolith::talus
