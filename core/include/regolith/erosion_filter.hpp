// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Erosion filter: branching gullies and ridges laid over a smooth height
// function, octave by octave, every point on its own (no simulation, no
// neighbours), so any chunk of the planet comes out the same whenever it is
// made.
//
// After the Advanced Terrain Erosion Filter by Rune Skovbo Johansen
// (https://blog.runevision.com/2026/03/fast-and-gorgeous-erosion-filter.html),
// by way of Luke Mitchell's C# port, both under the Mozilla Public
// License 2.0. Built from exact_math.hpp: the same bits on every machine.
#pragma once

#include <cstdint>

namespace regolith {

struct ErosionFilterSettings {
	double scale_m = 600.0;        // gully spacing of the first octave
	double strength = 0.05;        // gully depth over spacing
	double gully_weight = 0.5;     // gullies against the sharpening of peaks and valleys
	double detail = 1.5;           // how far finer gullies reach onto gentle slopes
	double rounding[4] = {0.1, 0.0, 0.1, 2.0}; // ridges, creases, input, per octave
	double onset[2] = {3.0, 3.0};              // input slope, octave slope: above the original's 1.25, so gullies reach gentler ground
	double assumed_slope[2] = {0.7, 1.0};      // slope taken for gully directions, and how much of it
	double cell_scale = 0.7;
	int octaves = 8;
	double gain = 0.5;
	double lacunarity = 2.0;
	double normalization = 0.5;
	uint32_t seed = 1337;
};

// The filter at one point between octaves: everything the next octave
// needs. Smooth on the scale of the octaves done, so a finer level may
// interpolate it from a coarser one and carry on.
struct ErosionFilterState {
	double gully_x = 0.0, gully_y = 0.0; // the slope gullies follow, metres per metre
	double mask = 0.0;                   // how far gullies may cut here, 0..1
	double fade_target = 0.0;            // what flat ground fades toward, -1 creases to 1 ridges
	double height_m = 0.0;               // the gullies so far
	double flat_share = 0.0;             // 1 where the ground was too gentle to gully at all
};

struct HeightAndSlope {
	double height_m = 0.0, slope_x = 0.0, slope_y = 0.0;
};

// The shape of each noise octave: rolling ground, or sharp-crested ridges
// with rounded hollows between them (hills, mountains).
enum class GroundShape { ROLLING, RIDGED };

// Gradient noise, octaves p_first to p_last of wavelength p_longest_m /
// 2^octave, each p_relief of its wavelength high: the uneven ground the
// filter cuts its gullies into where the planet itself is flat.
HeightAndSlope rough_ground(double p_x_m, double p_y_m, double p_longest_m, int p_first, int p_last, double p_relief, uint32_t p_seed,
		GroundShape p_shape);

// The state before the first octave at a point whose broad ground slopes
// down (p_slope_x, p_slope_y), metres per metre, with full steepness
// p_steepness, and whose fade target (-1 in valleys, 1 on peaks) is
// p_fade_target.
ErosionFilterState erosion_filter_start(double p_slope_x, double p_slope_y, double p_steepness, double p_fade_target,
		const ErosionFilterSettings &p_settings);

// One octave's constants: the same at every point.
struct ErosionOctave {
	int index = 0;           // 0 is the coarsest
	double strength_m = 0.0; // how deep its gullies cut
	double frequency = 0.0;  // cells per metre
	double rounding = 0.0;   // its share of the ridge and crease rounding
};

ErosionOctave erosion_filter_octave_at(int p_octave, const ErosionFilterSettings &p_settings);

// Octave p_octave at point (p_x_m, p_y_m); octaves run in order.
void erosion_filter_octave(ErosionFilterState &r_state, double p_x_m, double p_y_m, const ErosionOctave &p_octave, const ErosionFilterSettings &p_settings);

// The sum of the first p_octaves octaves' strengths, metres: how far peaks
// rise and valleys sink where the ground is too gentle to gully.
double erosion_filter_magnitude(int p_octaves, const ErosionFilterSettings &p_settings);

} // namespace regolith
