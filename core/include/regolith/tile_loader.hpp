// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <list>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "regolith/height_tile.hpp"
#include "regolith/make_once.hpp"
#include "regolith/synth.hpp"

namespace regolith {

// Thread-safe LRU of decoded tiles. Levels at or below
// p_pinned_level are never evicted (the "never a hole" set).
class TileCache {
public:
	TileCache(size_t p_capacity, int p_pinned_level) :
			capacity_(p_capacity), pinned_level_(p_pinned_level) {}
	HeightTilePtr get(TileKey p_key);
	bool contains(TileKey p_key) const;
	void put(const HeightTilePtr &p_tile);
	size_t size() const;

private:
	struct Slot {
		HeightTilePtr tile;
		std::list<uint64_t>::iterator lru;
	};
	mutable std::mutex mutex_;
	std::unordered_map<uint64_t, Slot> map_;
	std::list<uint64_t> lru_; // front is most recent
	size_t capacity_;
	int pinned_level_;
};

// Produces tiles on worker threads: data levels from the pack,
// finer levels by subdividing their (recursively made) parent,
// with p_synth's passes at their levels (docs/synth.md).
class TileLoader {
public:
	TileLoader(const PackTileSource &p_source, TileCache &p_cache, int p_threads, const Synth *p_synth = nullptr);
	~TileLoader();

	// Higher priority runs sooner; asking again refreshes it.
	void request(TileKey p_key, float p_priority);
	// Drops requests nobody asked for since the last call.
	void end_frame();
	// Keys finished since the last call.
	std::vector<TileKey> take_finished();
	// Synchronous, on the calling thread.
	HeightTilePtr produce(TileKey p_key);
	// The tile's horizon page, made on first use.
	std::shared_ptr<const std::vector<uint8_t>> horizon(TileKey p_key);
	// The horizon page if a worker made it, else null: never
	// makes one (the main thread must not wait on that).
	std::shared_ptr<const std::vector<uint8_t>> horizon_ready(TileKey p_key);
	size_t pending() const;
	// Counts every tile made ready (heights and horizon), requested or
	// made on the way to one: a view filled while tiles were missing is
	// stale whenever this has moved on since.
	uint64_t ready_count() const { return ready_count_.load(); }
	// Mean milliseconds to make one tile, and how many, by level.
	void level_timing(int p_level, double &r_ms, uint64_t &r_count) const;

private:
	void worker();
	HeightTilePtr make(TileKey p_key);
	std::shared_ptr<const std::vector<uint8_t>> make_horizon(TileKey p_key, const HeightTilePtr &p_tile);
	HeightTilePtr pre_thermal(TileKey p_key);
	void relief_level(TileKey p_key, HeightTile &r_tile);
	void stamp_craters(TileKey p_key, HeightTile &r_tile, int p_band);

	const Synth *synth_;
	std::atomic<uint64_t> make_us_[32] = {};
	std::atomic<uint64_t> make_count_[32] = {};
	std::atomic<uint64_t> ready_count_{ 0 };
	std::mutex horizon_mutex_;
	MakeOnce<HeightTilePtr> making_tiles_;
	MakeOnce<std::shared_ptr<const std::vector<uint8_t>>> making_horizons_;
	std::mutex pre_mutex_;
	std::unordered_map<uint64_t, HeightTilePtr> pre_;
	std::list<uint64_t> pre_lru_;

	struct Request {
		float priority = 0.0f;
		uint64_t epoch = 0;
	};

	const PackTileSource &source_;
	TileCache &cache_;
	mutable std::mutex mutex_;
	std::condition_variable wake_;
	std::unordered_map<uint64_t, Request> queue_;
	std::unordered_set<uint64_t> in_flight_;
	std::vector<TileKey> finished_;
	uint64_t epoch_ = 1;
	bool stop_ = false;
	std::vector<std::thread> threads_;
};

} // namespace regolith
