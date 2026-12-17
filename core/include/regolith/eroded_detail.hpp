// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

#include "regolith/cube.hpp"
#include "regolith/height_tile.hpp"
#include "regolith/make_once.hpp"
#include "regolith/tile_layout.hpp"
#include "regolith/vec.hpp"

namespace regolith {

struct ErosionFilterState;

// Eroded ground below the pack's spacing (synthesis profile 3, Eroded,
// docs/synth.md): gullies and ridges from the erosion filter, uneven
// ground, and wind dunes on the flat lowlands, for a body whose pack holds
// its large-scale relief and nothing finer.
//
// Like the rest of synthesis, a level is its parent subdivided plus its
// own share: the filter octave and roughness octave its spacing newly
// resolves, and the dunes at their level. What the next octave needs (the
// filter's direction and mask) is kept per tile in a bounded cache, and
// made again from the parent when evicted. Every value is subdivided or
// computed per lattice point, so tiles agree bit for bit wherever they meet.
class ErodedDetail {
public:
	// The loader's tile at a key (cached, or made, recursively).
	using Produce = std::function<HeightTilePtr(TileKey)>;

	ErodedDetail(double p_r_ref, const TileLayout &p_layout);

	// Adds level p_tile.key's own share of the ground to r_tile, which
	// holds its parent subdivided (and its craters). p_pack_level is the
	// pack's finest level; p_produce gives the pack's tiles and the parents.
	void add(HeightTile &r_tile, int p_pack_level, const Produce &p_produce) const;

private:
	struct Ground;
	struct Frame;
	struct FaceState;
	struct State;
	struct LevelShare;
	using StatePtr = std::shared_ptr<const State>;

	// The pack tile and its state the last sample used: a tile's samples
	// mostly share one, so the shared caches are asked once per pack tile.
	struct PackTile {
		TileKey key;
		HeightTilePtr tile;
		StatePtr state;
	};

	struct Remembered {
		StatePtr state;
		std::list<uint64_t>::iterator lru;
	};

	struct Context {
		int pack_level;
		const Produce &produce;
	};

	StatePtr state(TileKey p_key, const Context &p_context) const;
	StatePtr remembered(TileKey p_key) const;
	void remember(const StatePtr &p_state) const;
	StatePtr make_level(TileKey p_key, const Context &p_context, HeightTile *r_tile) const;
	std::vector<float> neighbourhood_fade(const std::vector<float> &p_heights) const;
	void start_filter(State &r_state, const Context &p_context) const;
	void inherit(State &r_state, const State &p_parent) const;
	ErosionFilterState filter_start(const Frame &p_frame, const Ground &p_ground, double p_rugged) const;
	double ruggedness(const Ground &p_ground) const;
	LevelShare level_share(int p_level) const;
	double face_share(FaceState &r_face, size_t p_k, const Frame &p_frame, double p_fade, double p_rugged, const LevelShare &p_share) const;
	bool ground_at(TileKey p_key, int p_i, int p_j, const Context &p_context, PackTile &r_pack, Ground &r_ground) const;
	Frame frame(int p_face, const IVec3 &p_point, int64_t p_m, const DVec3 &p_dir) const;
	std::vector<int> faces_near(TileKey p_key) const;
	double face_weight(int p_face, const DVec3 &p_dir) const;
	double sand_at(const DVec3 &p_dir, const Ground &p_ground) const;
	double dunes(const DVec3 &p_dir, double p_sand) const;
	DVec3 dir_at(TileKey p_key, int p_i, int p_j) const;
	double spacing(int p_level) const;
	int octaves_at(int p_level) const;

	double r_ref_;
	TileLayout layout_;
	int dune_level_;
	mutable std::mutex mutex_;
	mutable std::unordered_map<uint64_t, Remembered> states_;
	mutable std::list<uint64_t> lru_; // front is the most recent
	mutable MakeOnce<StatePtr> making_;
};

} // namespace regolith
