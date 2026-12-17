// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

#include "regolith/cube.hpp"
#include "regolith/erosion_filter.hpp"
#include "regolith/exact_math.hpp"
#include "regolith/synth.hpp"
#include "regolith/tile_loader.hpp"
#include "test.hpp"
#include "test_pack.hpp"

using namespace regolith;

namespace {

constexpr double BODY_RADIUS_M = 5000000.0;
const TileLayout LAYOUT{ 16, 2 };
const char *const PACK_PATH = "regolith_eroded_test.rgp";
constexpr int PACK_MAX_LEVEL = 2;
constexpr double PACK_STEP_M = 1.0 / 16.0;
// With 16 intervals a tile at level 14 has 34 m spacing: the level where
// the filter's first octaves, the uneven ground and the dunes all run.
constexpr int DETAIL_LEVEL = 14;
constexpr int RANDOM_TILES = 40;

SynthConfig eroded_config() {
	SynthConfig config;
	config.profile = Synth::ERODED_PROFILE;
	config.r_ref = BODY_RADIUS_M;
	config.intervals = LAYOUT.intervals;
	config.border = LAYOUT.border;
	return config;
}

struct ErodedLoader {
	PackTileSource source;
	const Synth synth{ eroded_config() };
	TileCache cache{ 100000, 1 };
	TileLoader loader{ source, cache, 0, &synth };
};

// A random tile at p_level, and every face edge's tiles too.
std::vector<TileKey> test_tiles(int p_level) {
	std::mt19937_64 rng(7);
	const uint32_t last = (1u << p_level) - 1;
	std::uniform_int_distribution<uint32_t> any(0, last);
	std::vector<TileKey> keys;
	for (int k = 0; k < RANDOM_TILES; ++k) {
		const int face = int(rng() % FACE_COUNT);
		keys.push_back(TileKey::make(face, p_level, any(rng), any(rng)));
		// a tile on a face edge, to compare across the fold
		keys.push_back(TileKey::make(face, p_level, last, any(rng)));
		keys.push_back(TileKey::make(face, p_level, any(rng), 0));
	}
	return keys;
}

uint32_t bits(float p_value) {
	uint32_t b;
	std::memcpy(&b, &p_value, sizeof(b));
	return b;
}

// Edge samples of a tile against the same lattice point in the tile that
// owns it: how many differ in any bit.
int differing_edge_samples(TileLoader &p_loader, const HeightTile &p_tile, int &r_compared) {
	const int n = LAYOUT.intervals;
	const int level = p_tile.key.level();
	const int64_t m = int64_t(n) << level;
	const uint32_t tiles = 1u << level;
	int differ = 0;
	for (int k = 0; k <= n; ++k) {
		const int edge[4][2] = { { 0, k }, { n, k }, { k, 0 }, { k, n } };
		for (const auto &e : edge) {
			const FaceSample c = canonical_sample(
					fold_lattice(p_tile.key.face(), int64_t(p_tile.key.x()) * n + e[0], int64_t(p_tile.key.y()) * n + e[1], m), m);
			const uint32_t tx = std::min(uint32_t(c.gi / n), tiles - 1), ty = std::min(uint32_t(c.gj / n), tiles - 1);
			const HeightTilePtr owner = p_loader.produce(TileKey::make(c.face, level, tx, ty));
			if (!owner) {
				continue;
			}
			++r_compared;
			const float mine = p_tile.at(LAYOUT, e[0], e[1]);
			const float theirs = owner->at(LAYOUT, int(c.gi - int64_t(tx) * n), int(c.gj - int64_t(ty) * n));
			differ += bits(mine) != bits(theirs);
		}
	}
	return differ;
}

} // namespace

TEST_CASE(eroded_tiles_meet_bit_identically) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader world;
	CHECK(world.source.open(PACK_PATH));
	int compared = 0, differ = 0;
	for (TileKey key : test_tiles(DETAIL_LEVEL)) {
		const HeightTilePtr tile = world.loader.produce(key);
		CHECK(tile != nullptr);
		if (tile) {
			differ += differing_edge_samples(world.loader, *tile, compared);
		}
	}
	std::printf("  %d edge samples against their owning tiles, within and across faces: %d differ\n", compared, differ);
	CHECK(compared > 0);
	CHECK(differ == 0);
	std::remove(PACK_PATH);
}

// At the pack's level a tile is the pack and its craters, nothing more.
TEST_CASE(eroded_pack_level_is_the_pack_and_craters) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader world;
	CHECK(world.source.open(PACK_PATH));
	const TileKey key = TileKey::make(0, PACK_MAX_LEVEL, 1, 1);
	const HeightTilePtr made = world.loader.produce(key);
	HeightTile pack;
	CHECK(made && world.source.load(key, pack));
	if (!made) {
		return;
	}
	std::vector<float> craters[2];
	world.synth.crater_values(key, LAYOUT, 0, craters[0]);
	world.synth.crater_values(key, LAYOUT, 1, craters[1]);
	int differ = 0;
	for (size_t k = 0; k < made->rho.size(); ++k) {
		const bool stamped = world.synth.crater_first_level(0) <= PACK_MAX_LEVEL || world.synth.crater_first_level(1) <= PACK_MAX_LEVEL;
		const float expected = stamped ? pack.rho[k] + craters[0][k] + craters[1][k] : pack.rho[k];
		differ += made->rho[k] != expected;
	}
	std::printf("  pack-level samples differing from pack plus craters: %d of %zu\n", differ, made->rho.size());
	CHECK(differ == 0);
	std::remove(PACK_PATH);
}

// Below the pack, a tile adds ground of its own to its parent's.
TEST_CASE(eroded_finer_levels_add_detail) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader world;
	CHECK(world.source.open(PACK_PATH));
	const TileKey key = TileKey::make(0, DETAIL_LEVEL, 5000, 7000);
	const HeightTilePtr child = world.loader.produce(key), parent = world.loader.produce(key.parent());
	CHECK(child && parent);
	if (!child || !parent) {
		return;
	}
	HeightTile inherited;
	subdivide(*parent, LAYOUT, int(key.x() & 1u) | int((key.y() & 1u) << 1), inherited);
	double largest_m = 0.0;
	for (size_t k = 0; k < child->rho.size(); ++k) {
		largest_m = std::max(largest_m, double(std::fabs(child->rho[k] - inherited.rho[k])));
	}
	std::printf("  level %d: largest change from its subdivided parent %.3f m\n", DETAIL_LEVEL, largest_m);
	CHECK(largest_m > 0.0);
	std::remove(PACK_PATH);
}

// Two loaders making the same tile from different starting points (one
// cold, one after its neighbours) must give the same bits.
TEST_CASE(eroded_tiles_do_not_depend_on_what_was_made_before) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader cold, warm;
	CHECK(cold.source.open(PACK_PATH) && warm.source.open(PACK_PATH));
	const TileKey key = TileKey::make(3, DETAIL_LEVEL, 9000, 1234);
	warm.loader.produce(TileKey::make(3, DETAIL_LEVEL, 9001, 1234));
	warm.loader.produce(TileKey::make(3, DETAIL_LEVEL, 9000, 1235));
	const HeightTilePtr a = cold.loader.produce(key), b = warm.loader.produce(key);
	CHECK(a && b);
	if (a && b) {
		CHECK(std::memcmp(a->rho.data(), b->rho.data(), a->rho.size() * sizeof(float)) == 0);
	}
	std::remove(PACK_PATH);
}

namespace {

// Level 19 of a 16-interval layout on BODY_RADIUS_M: a quarter turn over
// 16 << 19 intervals, 0.94 m apart near a face's centre.
constexpr int METRE_LEVEL = 19;
const double METRE_SPACING_M = BODY_RADIUS_M * exact::HALF_PI / double(int64_t(LAYOUT.intervals) << METRE_LEVEL);
// Natural plains measure 2 to 10 degrees of RMS slope at metre baselines
// (Kirk et al. 2008, HiRISE terrain models of Mars landing sites); the
// smoothest of them, about 2 degrees, is the floor.
const double LEAST_METRE_SLOPE_RMS = std::tan(2.0 * exact::PI / 180.0);
constexpr int METRE_TILES = 12;

// RMS of the sample-to-sample slope along x in p_tile, about its mean:
// the ground's own roughness, without the pack's overall tilt.
double rough_slope_rms(const HeightTile &p_tile) {
	const int n = LAYOUT.intervals;
	std::vector<double> slopes;
	double mean = 0.0;
	for (int j = 0; j <= n; ++j) {
		for (int i = 0; i < n; ++i) {
			slopes.push_back((p_tile.at(LAYOUT, i + 1, j) - p_tile.at(LAYOUT, i, j)) / METRE_SPACING_M);
			mean += slopes.back();
		}
	}
	mean /= double(slopes.size());
	double sum = 0.0;
	for (double s : slopes) {
		sum += (s - mean) * (s - mean);
	}
	return std::sqrt(sum / double(slopes.size()));
}

} // namespace

// At about a metre apart, even gentle ground is as rough as the smoothest
// natural plains, not smooth to the eye.
TEST_CASE(eroded_ground_is_rough_at_metre_scale) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader world;
	CHECK(world.source.open(PACK_PATH));
	const uint32_t centre = 1u << (METRE_LEVEL - 1);
	double sum_squares = 0.0;
	int made = 0;
	for (int k = 0; k < METRE_TILES; ++k) {
		const HeightTilePtr tile = world.loader.produce(TileKey::make(0, METRE_LEVEL, centre + 977u * uint32_t(k), centre + 613u * uint32_t(k)));
		if (!tile) {
			continue;
		}
		const double rms = rough_slope_rms(*tile);
		sum_squares += rms * rms;
		++made;
	}
	CHECK(made == METRE_TILES);
	const double slope_rms = made > 0 ? std::sqrt(sum_squares / made) : 0.0;
	std::printf("  %d tiles %.2f m apart: RMS slope %.2f deg, floor %.2f deg\n", made, METRE_SPACING_M,
			std::atan(slope_rms) * 180.0 / exact::PI, std::atan(LEAST_METRE_SLOPE_RMS) * 180.0 / exact::PI);
	CHECK(slope_rms >= LEAST_METRE_SLOPE_RMS);
	std::remove(PACK_PATH);
}

namespace {

// Level 14 on the test body: about 30 m spacing, the baseline hill slopes
// are usually quoted at (30 m digital elevation models).
constexpr int HILL_LEVEL = 14;
// Hill and mountain country on Earth has a good share of its ground over
// 30 degrees at 30 m; planet-wide, with the plains, at least 1% must be.
const double STEEP_SLOPE = std::tan(30.0 * exact::PI / 180.0);
constexpr double LEAST_STEEP_SHARE = 0.01;

} // namespace

// The ground is not all gentle: hill country has steep slopes.
TEST_CASE(eroded_ground_has_steep_hill_country) {
	test::write_swell_pack(PACK_PATH, LAYOUT, BODY_RADIUS_M, PACK_MAX_LEVEL, PACK_STEP_M);
	ErodedLoader world;
	CHECK(world.source.open(PACK_PATH));
	const double spacing_m = BODY_RADIUS_M * exact::HALF_PI / double(int64_t(LAYOUT.intervals) << HILL_LEVEL);
	int steep = 0, total = 0;
	for (TileKey key : test_tiles(HILL_LEVEL)) {
		const HeightTilePtr tile = world.loader.produce(key);
		if (!tile) {
			continue;
		}
		for (int j = 0; j < LAYOUT.intervals; ++j) {
			for (int i = 0; i < LAYOUT.intervals; ++i) {
				const double dx = (tile->at(LAYOUT, i + 1, j) - tile->at(LAYOUT, i, j)) / spacing_m;
				const double dy = (tile->at(LAYOUT, i, j + 1) - tile->at(LAYOUT, i, j)) / spacing_m;
				steep += std::hypot(dx, dy) > STEEP_SLOPE;
				++total;
			}
		}
	}
	const double share = total > 0 ? double(steep) / total : 0.0;
	std::printf("  %d samples %.0f m apart: %.2f%% over 30 deg, at least %.0f%% wanted\n", total, spacing_m, 100.0 * share,
			100.0 * LEAST_STEEP_SHARE);
	CHECK(share >= LEAST_STEEP_SHARE);
	std::remove(PACK_PATH);
}

namespace {

// One ridged octave, wavelength 1 m and relief 1, averaged over this many
// points a step apart: enough cells that the average settles.
constexpr int MEAN_GRID = 1000;
constexpr double MEAN_STEP = 0.37;
// Each level adds its own octaves on top of the coarser level's ground; a
// share that does not average to zero lifts the ground as levels stream in.
constexpr double LARGEST_MEAN = 0.01;

} // namespace

TEST_CASE(ridged_hills_average_to_zero_height) {
	double sum = 0.0;
	for (int j = 0; j < MEAN_GRID; ++j) {
		for (int i = 0; i < MEAN_GRID; ++i) {
			sum += rough_ground(i * MEAN_STEP, j * MEAN_STEP, 1.0, 0, 0, 1.0, 1538u, GroundShape::RIDGED).height_m;
		}
	}
	const double mean = sum / (double(MEAN_GRID) * MEAN_GRID);
	std::printf("  ridged octave mean height %+.4f of its relief, at most %.2f wanted\n", mean, LARGEST_MEAN);
	CHECK(std::fabs(mean) <= LARGEST_MEAN);
}
