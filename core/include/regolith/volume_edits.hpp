// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "regolith/vec.hpp"

namespace regolith {

// Edits to a body's ground as a volume: dug out, filled in, or blended
// toward a plane. The ground is solid below the generated surface; the
// edits apply on top of that in order. They exist only where edited, in
// chunks of CHUNK_CELLS voxels of VOXEL_M, and are meshed per chunk with
// surface nets. Everything is body-fixed metres, and the same list of
// edits rebuilds the same ground bit for bit on any machine.

constexpr int CHUNK_CELLS = 16;
constexpr double VOXEL_M = 1.0;
constexpr double CHUNK_M = CHUNK_CELLS * VOXEL_M;
// the largest brush an edit may have (m)
constexpr double MAX_EDIT_RADIUS_M = 64.0;
// chunk coordinates are packed in 21 signed bits each: a body up to
// 2^20 chunks (16 777 km) from its centre
constexpr int64_t CHUNK_COORD_LIMIT = int64_t(1) << 20;

enum class VolumeEditKind : uint8_t {
	DIG = 0, // the sphere is emptied
	FILL = 1, // the sphere is made solid
	PLANE = 2, // inside the sphere the ground blends toward the plane through centre
};

struct VolumeEdit {
	VolumeEditKind kind = VolumeEditKind::DIG;
	DVec3 centre; // body-fixed m
	double radius = 0.0; // m
	DVec3 normal; // PLANE: unit, out of the ground
	double strength = 1.0; // PLANE: 0 nothing, 1 the plane itself
};

// Finite, inside the chunk range, with a sane radius, normal and strength.
bool valid_edit(const VolumeEdit &p_edit);

struct ChunkCoord {
	int64_t x = 0;
	int64_t y = 0;
	int64_t z = 0;
	bool operator==(const ChunkCoord &) const = default;
	uint64_t key() const;
	static ChunkCoord from_key(uint64_t p_key);
	static ChunkCoord of(const DVec3 &p_point);
	DVec3 origin() const { return DVec3(double(x), double(y), double(z)) * CHUNK_M; }
};

// One chunk's surface: vertices relative to its origin, triangles
// counter-clockwise seen from outside the solid.
struct ChunkMesh {
	DVec3 origin; // body-fixed m
	std::vector<FVec3> vertices;
	std::vector<FVec3> normals; // out of the solid
	// 1 under open sky, toward 0 under rock: the sky's light here
	std::vector<float> sky;
	std::vector<uint32_t> indices;
};

// What an edit changed.
struct VolumeChange {
	std::vector<ChunkCoord> remeshed; // chunks whose surface may have moved
	std::vector<ChunkCoord> added; // chunks newly edited: the generated ground gives way there
};

// The generated ground's radius under a unit body-fixed direction (m).
using SurfaceRadius = std::function<double(const DVec3 &)>;

class VolumeEdits {
public:
	// Chunks within p_margin_m of an edit count as edited, so the
	// generated ground they replace stays untouched that far around it.
	explicit VolumeEdits(double p_margin_m);

	// Appends a valid edit.
	bool add(const VolumeEdit &p_edit, VolumeChange &r_change);
	void clear();
	const std::vector<VolumeEdit> &edits() const { return edits_; }
	const std::unordered_set<uint64_t> &edited_chunks() const { return edited_; }
	bool edited(const ChunkCoord &p_chunk) const { return edited_.count(p_chunk.key()) != 0; }
	// The generated ground is replaced here: inside the edited chunks and
	// at least a voxel from their outside, where the chunk meshes reach.
	bool masked(const DVec3 &p_point) const;

	// > 0 in solid ground, < 0 in the open; about metres from the surface.
	double density(const DVec3 &p_point, const SurfaceRadius &p_surface) const;
	// Solid volume p_edit would add, negative when it removes (m^3).
	double change(const VolumeEdit &p_edit, const SurfaceRadius &p_surface) const;
	// Metres down (along -p_up) from p_point to solid ground, negative when
	// it is inside the ground; NaN when no edit is near or none within reach.
	double clearance(const DVec3 &p_point, const DVec3 &p_up, const SurfaceRadius &p_surface) const;
	// p_surface must be the same function on every call: the generated
	// ground's samples are kept per chunk.
	ChunkMesh mesh(const ChunkCoord &p_chunk, const SurfaceRadius &p_surface) const;
	// Rock between p_point and the sun (unit p_to_sun): the ground's own and
	// the edits'. Looked for until the ray is in the open over unedited
	// ground, where the generated ground's horizon takes over.
	bool sun_blocked(const DVec3 &p_point, const DVec3 &p_to_sun, const SurfaceRadius &p_surface) const;
	// Where the segment p_from to p_to first enters solid ground, the
	// generated ground's or the edits', as a share of its length (0..1);
	// NaN when it stays in the open.
	double first_solid(const DVec3 &p_from, const DVec3 &p_to, const SurfaceRadius &p_surface) const;

private:
	double apply_edits(const DVec3 &p_point, double p_density, const std::vector<uint32_t> &p_list) const;
	const std::vector<uint32_t> &edits_near(const ChunkCoord &p_chunk) const;

	double margin_m_;
	std::vector<VolumeEdit> edits_;
	// per chunk, the edits that reach any sample its mesh reads, in order
	std::unordered_map<uint64_t, std::vector<uint32_t>> near_;
	std::unordered_set<uint64_t> edited_;
	// per meshed chunk, the generated ground's density at its samples
	mutable std::unordered_map<uint64_t, std::vector<double>> ground_;
};

} // namespace regolith
