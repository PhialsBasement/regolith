// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "regolith/talus.hpp"
#include "talus_raytrace.hpp"

// A group's children as voxels: candidate voxels from the children (their
// triangles voxelized, their voxels re-binned), each sampled by rays
// against the full-detail mesh for its coverage and normal distribution,
// the weakest dropped until the count matches the total coverage, then
// packed into 4x4x4 bricks.
namespace regolith::talus {

using VoxelKey = std::array<int32_t, 3>;

// What a group's children hand the voxelizer, in the group's frame.
struct VoxelSource {
	std::vector<std::array<float, 9>> triangles;
	// voxels of voxel children (and voxels dropped before), placed: centre
	// and half extent per axis
	std::vector<std::array<float, 6>> boxes;
};

struct VoxelResult {
	std::vector<Brick> bricks; // positions in voxels of p_size
	std::vector<VoxelAttributes> voxels; // in brick and mask order
	std::vector<VoxelKey> dropped; // to be sampled again a level up
};

VoxelResult voxelize(const VoxelSource &p_source, float p_size, const RayScene &p_scene);

// Each voxel of p_bricks (at p_size) as a box: centre and half extent per axis (m).
void brick_voxel_boxes(const Brick *p_bricks, size_t p_count, float p_size, std::vector<std::array<float, 6>> &r_boxes);

} // namespace regolith::talus
