// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
// Advanced Terrain Erosion Filter and Phacelle Noise copyright (c) 2025
// Rune Skovbo Johansen; C# port by Luke Mitchell, 2026; C++ port for Regolith.
#include "regolith/erosion_filter.hpp"

#include <algorithm>
#include <cmath>

#include "regolith/exact_math.hpp"

namespace regolith {

namespace {

constexpr double TAU = 6.283185307179586;
constexpr double TINY = 1e-10;
constexpr double PHASE_OFFSET = 0.25; // of a cycle: cell centres sit on a ridge
constexpr double OCTAVE_TURN_RAD = 1.1;
constexpr double BELL_REACH = 1.5; // cells: the jitter keeps every other cell point at least this far
constexpr int MOST_ROUGH_OCTAVES = 16;

struct V2 {
	double x, y;
};

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double lerp(double a, double b, double t) { return a + (b - a) * t; }

double pow_inv(double t, double power) { return 1.0 - exact::pow(1.0 - clamp01(t), power); }

double ease_out(double t) {
	const double v = 1.0 - clamp01(t);
	return 1.0 - v * v;
}

double smooth_start(double t, double smoothing) {
	if (t >= smoothing) {
		return t - 0.5 * smoothing;
	}
	return 0.5 * t * t / smoothing;
}

uint64_t mix64(uint64_t z) {
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return z ^ (z >> 31);
}

// A point in -1..1 on each axis for grid cell (x, y): an integer hash, since
// cells millions across a face leave a float hash no fraction to work with.
V2 hash2(double p_x, double p_y, uint32_t p_seed) {
	const uint64_t h = mix64(uint64_t(int64_t(p_x)) * 0x9E3779B97F4A7C15ull ^ uint64_t(int64_t(p_y)) * 0xC2B2AE3D27D4EB4Full ^
			0x632BE59BD9B4E019ull * (uint64_t(p_seed) + 1));
	constexpr double UNIT = 1.0 / double(1u << 31);
	return {double(uint32_t(h)) * UNIT - 1.0, double(uint32_t(h >> 32)) * UNIT - 1.0};
}

struct Phacelle {
	double cosine, sine; // the stripe's height wave and slope wave, normalised
	V2 side;             // across the stripes, scaled to the wave's rate of change
};

// Stripes along p_dir (unit), blended over a 4x4 block of jittered cells.
Phacelle phacelle_noise(V2 p_point, V2 p_dir, double p_freq, double p_normalization, uint32_t p_seed) {
	const V2 side = {-p_dir.y * p_freq * TAU, p_dir.x * p_freq * TAU};
	const double offset = PHASE_OFFSET * TAU;
	const double ix = std::floor(p_point.x), iy = std::floor(p_point.y);
	const double fx = p_point.x - ix, fy = p_point.y - iy;
	double cos_sum = 0.0, sin_sum = 0.0, weight_sum = 0.0;
	for (int i = -1; i <= 2; ++i) {
		for (int j = -1; j <= 2; ++j) {
			const V2 jitter = hash2(ix + i, iy + j, p_seed);
			const double dx = fx - i - 0.5 * jitter.x, dy = fy - j - 0.5 * jitter.y;
			// bell weight, 1 at the cell point and 0 from BELL_REACH cells out:
			// no cell outside the block reaches here
			const double fall = 1.0 - (dx * dx + dy * dy) / (BELL_REACH * BELL_REACH);
			if (fall <= 0.0) {
				continue; // most of the block's corners: out of reach
			}
			const double weight = (fall * fall) * (fall * fall);
			double wave_sin, wave_cos;
			exact::sincos(dx * side.x + dy * side.y + offset, wave_sin, wave_cos);
			cos_sum += wave_cos * weight;
			sin_sum += wave_sin * weight;
			weight_sum += weight;
		}
	}
	const double c = cos_sum / weight_sum, s = sin_sum / weight_sum;
	const double magnitude = std::max(1.0 - p_normalization, std::sqrt(c * c + s * s));
	return {c / magnitude, s / magnitude, side};
}

V2 normalized(V2 v) {
	const double length = exact::hypot(v.x, v.y);
	return length > TINY ? V2{v.x / length, v.y / length} : V2{0.0, 0.0};
}

double sign(double v) { return v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); }

// Gradient noise and its derivatives (Inigo Quilez, MIT: shadertoy.com/view/XdXBRH).
HeightAndSlope gradient_noise(double p_x, double p_y, uint32_t p_seed) {
	const double ix = std::floor(p_x), iy = std::floor(p_y);
	const double fx = p_x - ix, fy = p_y - iy;
	const double ux = fx * fx * fx * (fx * (fx * 6.0 - 15.0) + 10.0), uy = fy * fy * fy * (fy * (fy * 6.0 - 15.0) + 10.0);
	const double dux = 30.0 * fx * fx * (fx * (fx - 2.0) + 1.0), duy = 30.0 * fy * fy * (fy * (fy - 2.0) + 1.0);
	const V2 ga = hash2(ix, iy, p_seed), gb = hash2(ix + 1.0, iy, p_seed), gc = hash2(ix, iy + 1.0, p_seed), gd = hash2(ix + 1.0, iy + 1.0, p_seed);
	const double va = ga.x * fx + ga.y * fy, vb = gb.x * (fx - 1.0) + gb.y * fy;
	const double vc = gc.x * fx + gc.y * (fy - 1.0), vd = gd.x * (fx - 1.0) + gd.y * (fy - 1.0);
	const double k = va - vb - vc + vd;
	return {va + ux * (vb - va) + uy * (vc - va) + ux * uy * k,
		ga.x + ux * (gb.x - ga.x) + uy * (gc.x - ga.x) + ux * uy * (ga.x - gb.x - gc.x + gd.x) + dux * (uy * k + vb - va),
		ga.y + ux * (gb.y - ga.y) + uy * (gc.y - ga.y) + ux * uy * (ga.y - gb.y - gc.y + gd.y) + duy * (ux * k + vc - va)};
}

// Noise folded into ridges: crests where it crosses zero, squared so
// the hollows between them round off. Zero mean, as the noise: each
// finer level must leave the ground's average height where the coarser
// one drew it, or the ground jumps as levels stream in.
HeightAndSlope ridged(const HeightAndSlope &p_noise) {
	constexpr double MEAN = 0.7514; // of (1 - |noise|)^2, measured over 16 million points and four seeds
	const double a = 1.0 - std::fabs(p_noise.height_m);
	const double d = -2.0 * a * sign(p_noise.height_m);
	return {a * a - MEAN, d * p_noise.slope_x, d * p_noise.slope_y};
}

} // namespace

HeightAndSlope rough_ground(double p_x_m, double p_y_m, double p_longest_m, int p_first, int p_last, double p_relief, uint32_t p_seed,
		GroundShape p_shape) {
	// each octave turned, so no lattice axis lines up through them
	static const struct Turns {
		double c[MOST_ROUGH_OCTAVES], s[MOST_ROUGH_OCTAVES];
		Turns() {
			for (int k = 0; k < MOST_ROUGH_OCTAVES; ++k) {
				exact::sincos(OCTAVE_TURN_RAD * k, s[k], c[k]);
			}
		}
	} turns;
	HeightAndSlope sum;
	for (int octave = std::max(0, p_first); octave <= std::min(p_last, MOST_ROUGH_OCTAVES - 1); ++octave) {
		const double wavelength = std::ldexp(p_longest_m, -octave);
		const double c = turns.c[octave], s = turns.s[octave];
		const double u = (c * p_x_m + s * p_y_m) / wavelength, v = (-s * p_x_m + c * p_y_m) / wavelength;
		HeightAndSlope n = gradient_noise(u, v, p_seed + 17 * uint32_t(octave));
		if (p_shape == GroundShape::RIDGED) {
			n = ridged(n);
		}
		sum.height_m += p_relief * wavelength * n.height_m;
		sum.slope_x += p_relief * (c * n.slope_x - s * n.slope_y);
		sum.slope_y += p_relief * (s * n.slope_x + c * n.slope_y);
	}
	return sum;
}

ErosionFilterState erosion_filter_start(double p_slope_x, double p_slope_y, double p_steepness, double p_fade_target,
		const ErosionFilterSettings &s) {
	ErosionFilterState state;
	state.fade_target = std::clamp(p_fade_target, -1.0, 1.0);
	const double slope_length = std::max(exact::hypot(p_slope_x, p_slope_y), TINY);
	const double steepness = std::max(p_steepness, TINY);
	const double input_rounding = lerp(s.rounding[1], s.rounding[0], clamp01(state.fade_target + 0.5)) * s.rounding[2];
	state.mask = ease_out(smooth_start(steepness * s.onset[0], input_rounding * s.onset[0]));
	state.flat_share = 1.0 - state.mask;
	// gully directions follow the slope, taken partly at an assumed steepness
	const double assumed = s.assumed_slope[0] / slope_length;
	state.gully_x = lerp(p_slope_x, p_slope_x * assumed, s.assumed_slope[1]);
	state.gully_y = lerp(p_slope_y, p_slope_y * assumed, s.assumed_slope[1]);
	return state;
}

ErosionOctave erosion_filter_octave_at(int p_octave, const ErosionFilterSettings &s) {
	ErosionOctave o;
	o.index = p_octave;
	o.strength_m = s.strength * s.scale_m * exact::pow(s.gain, double(p_octave));
	o.frequency = exact::pow(s.lacunarity, double(p_octave)) / (s.scale_m * s.cell_scale);
	o.rounding = exact::pow(s.rounding[3], double(p_octave));
	return o;
}

void erosion_filter_octave(ErosionFilterState &r_state, double p_x_m, double p_y_m, const ErosionOctave &p_o, const ErosionFilterSettings &s) {
	const double strength = p_o.strength_m, freq = p_o.frequency, rounding_mult = p_o.rounding;
	Phacelle ph = phacelle_noise({ p_x_m * freq, p_y_m * freq }, normalized({ r_state.gully_x, r_state.gully_y }), s.cell_scale, s.normalization,
			s.seed + uint32_t(p_o.index));
	// back to metres, pointing down the slope
	ph.side = { -ph.side.x * freq, -ph.side.y * freq };
	const double sloping = std::fabs(ph.sine);
	// later octaves branch off these gullies as if their sides were straight
	r_state.gully_x += sign(ph.sine) * ph.side.x * strength * s.gully_weight;
	r_state.gully_y += sign(ph.sine) * ph.side.y * strength * s.gully_weight;
	// gullies fade toward the target where the ground (or a coarser gully) is flat
	const double faded = lerp(r_state.fade_target, ph.cosine * s.gully_weight, r_state.mask);
	r_state.height_m += faded * strength;
	r_state.fade_target = faded;
	const double octave_rounding = lerp(s.rounding[1], s.rounding[0], clamp01(ph.cosine + 0.5)) * rounding_mult;
	r_state.mask = pow_inv(r_state.mask, s.detail) * ease_out(smooth_start(sloping * s.onset[1], octave_rounding * s.onset[1]));
}

double erosion_filter_magnitude(int p_octaves, const ErosionFilterSettings &s) {
	double magnitude = 0.0;
	for (int octave = 0; octave < p_octaves; ++octave) {
		magnitude += s.strength * s.scale_m * exact::pow(s.gain, double(octave));
	}
	return magnitude;
}

} // namespace regolith
