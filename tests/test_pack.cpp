// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "test_pack.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "regolith/codec.hpp"
#include "regolith/cube.hpp"
#include "regolith/pack.hpp"
#include "regolith/synth.hpp"

namespace regolith::test {

namespace {

constexpr double SWELL_HEIGHT_M = 3000.0;

// The pack's terrain: smooth swells, in pack steps.
std::vector<int32_t> swell_samples(TileKey p_key, const TileLayout &p_layout, double p_step_m) {
	std::vector<int32_t> samples(size_t(p_layout.count()));
	for (int j = -p_layout.border; j <= p_layout.intervals + p_layout.border; ++j) {
		for (int i = -p_layout.border; i <= p_layout.intervals + p_layout.border; ++i) {
			const DVec3 dir = Synth::sample_dir(p_key, p_layout, i, j);
			const double rho = SWELL_HEIGHT_M * std::sin(6.0 * dir.x) * std::cos(5.0 * dir.y + dir.z);
			samples[size_t(p_layout.index(i, j))] = int32_t(std::llround(rho / p_step_m));
		}
	}
	return samples;
}

// Every tile of the pack, in the ascending order a pack needs.
std::vector<TileKey> pack_keys(int p_max_level) {
	std::vector<TileKey> keys;
	for (int face = 0; face < FACE_COUNT; ++face) {
		for (int level = 0; level <= p_max_level; ++level) {
			const uint32_t tiles = 1u << level;
			for (uint32_t x = 0; x < tiles; ++x) {
				for (uint32_t y = 0; y < tiles; ++y) {
					keys.push_back(TileKey::make(face, level, x, y));
				}
			}
		}
	}
	std::sort(keys.begin(), keys.end(), [](TileKey p_a, TileKey p_b) { return p_a.bits < p_b.bits; });
	return keys;
}

} // namespace

void write_swell_pack(const char *p_path, const TileLayout &p_layout, double p_r_ref, int p_max_level, double p_step_m) {
	PackHeader header;
	header.body = "test";
	header.intervals = uint32_t(p_layout.intervals);
	header.border = uint32_t(p_layout.border);
	header.step = p_step_m;
	header.r_ref = p_r_ref;
	header.codec = CODEC_MED;
	header.max_level = uint32_t(p_max_level);
	PackWriter writer;
	writer.open(p_path, header, "");
	for (TileKey key : pack_keys(p_max_level)) {
		const std::vector<int32_t> samples = swell_samples(key, p_layout, p_step_m);
		writer.add(key, encode_tile(samples.data(), p_layout.side(), CODEC_MED, 1), 0, 0);
	}
	writer.finish();
}

} // namespace regolith::test
