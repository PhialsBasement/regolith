// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "regolith/height_tile.hpp"
#include "regolith/eroded_detail.hpp"
#include "regolith/tile_layout.hpp"
#include "regolith/vec.hpp"

namespace regolith {

// mors's terrain detail, ported from planet_streamer.gd and
// terra_fine.gd (see docs/synth.md). Stages run at the level
// whose spacing matches mors's grid: detail and dunes at 200 m,
// the roughness band at 50 m, relief and thermal at 12.5 m.
struct SynthConfig {
	int profile = 0; // 0 none, 1 Mars, 2 Phobos, 3 Eroded
	double r_ref = 0.0;
	int intervals = 208;
	int border = 2; // the pack's tile border
	int detail_level = 7; // 200 m
	int rough_level = 9; // 50 m
	int relief_level = 11; // 12.5 m
	int relief_margin = 48; // thermal reach (40 steps) + slack
};

// Viking-mosaic darkness, 0..1, equirect (lon -180..180).
struct DarkField {
	int w = 0;
	int h = 0;
	std::vector<float> v;
	float sample(double p_lat_deg, double p_lon_deg) const;
};

class Synth {
public:
	explicit Synth(const SynthConfig &p_config);
	~Synth();

	const SynthConfig &config() const { return config_; }
	bool eroded() const { return config_.profile == ERODED_PROFILE; }
	// The eroded ground below the pack; used by the Eroded profile only.
	const ErodedDetail &eroded_detail() const { return eroded_detail_; }
	static constexpr int ERODED_PROFILE = 3;
	bool enabled() const { return config_.profile != 0; }
	void set_dark(std::shared_ptr<const DarkField> p_dark) { dark_ = std::move(p_dark); }
	// Height margin synthesis can add over the pack's bounds.
	double bounds_pad() const { return enabled() ? 140.0 : 0.0; }

	// Per-level passes on a full tile (border included).
	void detail(HeightTile &r_tile, const TileLayout &p_lay) const;
	void roughness(HeightTile &r_tile, const TileLayout &p_lay) const;
	// Also fills r_tile.repose for thermal().
	void relief(HeightTile &r_tile, const TileLayout &p_lay) const;
	// One crater band's height at every sample of a tile (border
	// included); false, all zeros, when none reach it.
	bool crater_values(TileKey p_key, const TileLayout &p_lay, int p_band, std::vector<float> &r_out) const;
	// Levels a band is stamped at: from the first that resolves
	// its biggest craters to the one resolving its smallest.
	int crater_first_level(int p_band) const {
		const double want = p_band == 0 ? 250.0 : 62.5; // m, a quarter of the biggest
		int level = 0;
		while (level < crater_last_level(p_band) && spacing(level) > want) {
			++level;
		}
		return level;
	}
	int crater_last_level(int p_band) const { return p_band == 0 ? config_.rough_level : config_.relief_level; }
	void borehole(HeightTile &r_tile, const TileLayout &p_lay) const;
	// Thermal relaxation on a square grid of side p_n.
	void thermal(std::vector<float> &r_h, const std::vector<float> &p_rep, int p_n, double p_spacing) const;
	// Geology page: RGBA8 at quarter resolution, border 1.
	void geology(TileKey p_key, const TileLayout &p_lay, std::vector<uint8_t> &r_rgba) const;
	void geology_at(const DVec3 &p_dir, uint8_t r_out[4]) const;
	static int geology_side(const TileLayout &p_lay) { return p_lay.intervals / 4 + 3; }

	double spacing(int p_level) const;
	static DVec3 sample_dir(TileKey p_key, const TileLayout &p_lay, int p_i, int p_j);

private:
	struct Noises;
	struct SmallCrater {
		DVec3 dir;
		double ry = 0.0;
		double depth = 0.0;
		double cos_reach = 0.0;
	};
	void small_craters_near(const DVec3 &p_dir, double p_radius, int p_band, std::vector<SmallCrater> &r_out) const;
	double small_crater_sum(const DVec3 &p_dir, const std::vector<SmallCrater> &p_list) const;

	SynthConfig config_;
	std::unique_ptr<Noises> noise_;
	std::shared_ptr<const DarkField> dark_;
	ErodedDetail eroded_detail_;
};

} // namespace regolith
