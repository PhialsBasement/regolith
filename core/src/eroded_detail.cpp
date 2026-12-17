// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/eroded_detail.hpp"

#include <algorithm>
#include <cmath>

#include "FastNoiseLite.h"
#include "regolith/erosion_filter.hpp"
#include "regolith/exact_math.hpp"
#include "regolith/parallel_rows.hpp"

namespace regolith {

namespace {

constexpr double QUARTER_PI = exact::PI / 4.0;

// Filter states kept for making finer tiles; an evicted one is made again
// from its parent.
constexpr size_t STATE_CACHE_TILES = 128;

// A feature goes in at the first level with at least this many samples
// across its wavelength.
constexpr double SAMPLES_PER_WAVELENGTH = 4.0;

// Fade target: how far a pack sample stands above its 3 x 3
// neighbourhood, against RELIEF_SHARE times the neighbourhood's spread.
constexpr double RELIEF_SHARE = 1.5;
constexpr double LEAST_RELIEF_M = 1.0;

// Uneven ground, per octave RELIEF of its wavelength high (about its
// slope): the broad octaves steer the gullies, the fine only roughen,
// to a few degrees of slope at metre baselines as on natural ground.
constexpr double BROAD_LONGEST_M = 1000.0; // octaves 1000, 500, 250, 125 m
constexpr int BROAD_OCTAVES = 4;
constexpr double FINE_LONGEST_M = 32.0; // octaves 32, 16, 8, 4 m
constexpr int FINE_OCTAVES = 4;
constexpr double ROUGH_RELIEF = 0.01;
constexpr double FINE_ROUGH_RELIEF = 0.04;
constexpr uint32_t ROUGH_SEED = 1338;
constexpr uint32_t FINE_ROUGH_SEED = 1438;

// Hill country: sharp-crested ridged hills, per octave HILL_RELIEF of its
// wavelength high where the ground is fully rugged (a 2 km octave some
// 250 m), none on plains. The erosion filter then cuts their valleys.
constexpr double HILL_LONGEST_M = 2048.0; // octaves 2048, 1024, 512, 256, 128 m
constexpr int HILL_OCTAVES = 5;
constexpr double HILL_RELIEF = 0.12;
constexpr uint32_t HILL_SEED = 1538;

// Ruggedness, 0..1: hill country in broad patches (noise this wavelength,
// over the first threshold some hills, over the second all), and wherever
// the pack itself is steep; LEAST_RUGGED on the plains.
constexpr double RUGGED_PATCH_WAVELENGTH_M = 60000.0;
constexpr double RUGGED_PATCH_NOISE[2] = { -0.1, 0.35 };
constexpr double RUGGED_PACK_SLOPE[2] = { 0.015, 0.08 }; // metres per metre
constexpr double LEAST_RUGGED = 0.08;
constexpr double RUGGED_NOISE_OFFSET = 51.0;

// The filter's patterns are laid out per cube face; within this many
// metres of a face edge the faces' patterns are blended, so no seam shows.
constexpr double FACE_BLEND_M = 1500.0;
// A tile keeps a face's state where the face's weight could be above zero
// at it or at any finer tile within it: the blend widened by a few of the
// tile's samples. Tested every FACE_TEST_STRIDE samples, well inside that.
constexpr double FACE_KEEP_SAMPLES = 16.0;
constexpr int FACE_TEST_STRIDE = 4;

// Dunes: transverse ridges across one planet-wide wind axis, crests bent
// by noise and broken where sand is thin. The wind axis's own poles,
// where the crests would close into rings, get no dunes.
constexpr double DUNE_WAVELENGTH_M = 280.0;
constexpr double DUNE_HEIGHT_TO_WAVELENGTH = 0.06;
constexpr double DUNE_STOSS_SHARE = 0.75; // of a wavelength: the gentle windward side
constexpr double CREST_BEND_M = 150.0;
constexpr double CREST_BEND_WAVELENGTH_M = 1200.0;
constexpr double CREST_BREAK_WAVELENGTH_M = 900.0;
constexpr double SAND_WAVELENGTH_M = 30000.0;
constexpr double SAND_FLAT_SLOPE[2] = { 0.03, 0.08 }; // pack slope: sand lies below the first, none above the second
constexpr double SAND_LOW_FADE[2] = { -0.2, 0.3 }; // fade target: sand in the hollows
constexpr double WIND_POLE_DOT[2] = { 0.85, 0.95 };
const DVec3 WIND_AXIS = normalize(DVec3(0.31, 0.82, 0.48));

// The filter as published, its gullies twice as deep: hill country's
// valleys, not shallow rills. Gentle ground is still left alone.
const ErosionFilterSettings FILTER = [] {
	ErosionFilterSettings s;
	s.strength = 0.1;
	return s;
}();

double smoothstep(double p_lo, double p_hi, double p_x) {
	const double t = std::clamp((p_x - p_lo) / (p_hi - p_lo), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

double catmull_rom(double p_a, double p_b, double p_c, double p_d, double p_t) {
	return p_b + 0.5 * p_t * (p_c - p_a + p_t * (2.0 * p_a - 5.0 * p_b + 4.0 * p_c - p_d + p_t * (3.0 * (p_b - p_c) + p_d - p_a)));
}

double catmull_rom_slope(double p_a, double p_b, double p_c, double p_d, double p_t) {
	return 0.5 * (p_c - p_a + p_t * (2.0 * (2.0 * p_a - 5.0 * p_b + 4.0 * p_c - p_d) + p_t * 3.0 * (3.0 * (p_b - p_c) + p_d - p_a)));
}

// 3D noise for the dunes: single precision, but without any library maths.
const fastnoiselite::FastNoiseLite &dune_noise() {
	static const fastnoiselite::FastNoiseLite noise = [] {
		fastnoiselite::FastNoiseLite n(7151);
		n.SetNoiseType(fastnoiselite::FastNoiseLite::NoiseType_OpenSimplex2);
		n.SetFrequency(1.0f);
		return n;
	}();
	return noise;
}

double noise_at(const DVec3 &p_metres, double p_wavelength_m, double p_offset) {
	const DVec3 p = p_metres * (1.0 / p_wavelength_m) + DVec3(p_offset, p_offset, p_offset);
	return double(dune_noise().GetNoise(float(p.x), float(p.y), float(p.z)));
}

// Metres moved per unit of unwarped face coordinate (cx, cy) at p_dir on
// p_face: R * d(direction)/dc.
void face_tangents(int p_face, const DVec3 &p_dir, double p_r_ref, DVec3 &r_x, DVec3 &r_y) {
	const FaceAxes &axes = face_axes(p_face);
	const DVec3 u = cast<double>(axes.u), v = cast<double>(axes.v);
	const double depth = dot(cast<double>(axes.f), p_dir); // 1 / |f + u a + v b|
	const double a = dot(u, p_dir) / depth, b = dot(v, p_dir) / depth;
	r_x = (u - p_dir * dot(p_dir, u)) * (depth * QUARTER_PI * (1.0 + a * a) * p_r_ref);
	r_y = (v - p_dir * dot(p_dir, v)) * (depth * QUARTER_PI * (1.0 + b * b) * p_r_ref);
}

std::vector<float> subdivided(TileKey p_parent, const std::vector<float> &p_field, const TileLayout &p_layout, int p_quadrant) {
	HeightTile parent, child;
	parent.key = p_parent;
	parent.rho = p_field;
	subdivide(parent, p_layout, p_quadrant, child);
	return std::move(child.rho);
}

int quadrant_of(TileKey p_key) {
	return int(p_key.x() & 1u) | int((p_key.y() & 1u) << 1);
}

// Octaves of a series p_longest_m, p_longest_m / 2, ... that p_spacing
// resolves, at most p_most.
int resolved_octaves(double p_longest_m, int p_most, double p_spacing) {
	int octaves = 0;
	while (octaves < p_most && std::ldexp(p_longest_m, -octaves) >= SAMPLES_PER_WAVELENGTH * p_spacing) {
		++octaves;
	}
	return octaves;
}

} // namespace

// The pack's surface at one point of a finer level.
struct ErodedDetail::Ground {
	double fade = 0.0;
	DVec3 gradient; // metres per metre, tangent to the sphere
	DVec3 dir;
};

// One cube face's coordinates at a point.
struct ErodedDetail::Frame {
	double x_m = 0.0, y_m = 0.0; // face metres: R * pi / 2 across the face
	double stretch_x = 0.0, stretch_y = 0.0; // true metres per face metre
	DVec3 axis_x, axis_y; // unit directions of +x and +y
};

// The filter's state between octaves in one face's pattern, per sample.
struct ErodedDetail::FaceState {
	static constexpr int FIELD_COUNT = 5;
	int face = 0;
	std::vector<float> fields[FIELD_COUNT]; // gully x, gully y, mask, fade target, flat share

	ErosionFilterState get(size_t p_k) const {
		ErosionFilterState s;
		s.gully_x = fields[0][p_k];
		s.gully_y = fields[1][p_k];
		s.mask = fields[2][p_k];
		s.fade_target = fields[3][p_k];
		s.flat_share = fields[4][p_k];
		return s;
	}

	void set(size_t p_k, const ErosionFilterState &p_s) {
		fields[0][p_k] = float(p_s.gully_x);
		fields[1][p_k] = float(p_s.gully_y);
		fields[2][p_k] = float(p_s.mask);
		fields[3][p_k] = float(p_s.fade_target);
		fields[4][p_k] = float(p_s.flat_share);
	}
};

// What a tile's finer tiles build on.
struct ErodedDetail::State {
	TileKey key;
	std::vector<float> fade; // fade target: the neighbourhood's at the pack level, the pack's below it
	std::vector<float> rugged; // ruggedness, from the first level with detail
	std::vector<FaceState> faces; // empty until the filter starts
};

// What one level newly resolves: the same at every sample.
struct ErodedDetail::LevelShare {
	std::vector<ErosionOctave> octaves;
	double magnitude_m = 0.0; // the new octaves' strengths
	int broad[2] = { 0, -1 }, fine[2] = { 0, -1 }, hills[2] = { 0, -1 }; // new roughness and hill octaves, first to last
};

ErodedDetail::ErodedDetail(double p_r_ref, const TileLayout &p_layout) :
		r_ref_(p_r_ref), layout_(p_layout), dune_level_(0) {
	while (SAMPLES_PER_WAVELENGTH * spacing(dune_level_) > DUNE_WAVELENGTH_M) {
		++dune_level_;
	}
}

double ErodedDetail::spacing(int p_level) const {
	return exact::PI / 2.0 * r_ref_ / double(int64_t(layout_.intervals) << p_level);
}

int ErodedDetail::octaves_at(int p_level) const {
	return resolved_octaves(FILTER.scale_m, FILTER.octaves, spacing(p_level));
}

DVec3 ErodedDetail::dir_at(TileKey p_key, int p_i, int p_j) const {
	const int64_t m = int64_t(layout_.intervals) << p_key.level();
	return lattice_dir(fold_lattice(p_key.face(), int64_t(p_key.x()) * layout_.intervals + p_i, int64_t(p_key.y()) * layout_.intervals + p_j, m), m);
}

void ErodedDetail::add(HeightTile &r_tile, int p_pack_level, const Produce &p_produce) const {
	if (r_tile.key.level() <= p_pack_level) {
		return;
	}
	const Context context{ p_pack_level, p_produce };
	const StatePtr made = make_level(r_tile.key, context, &r_tile);
	if (!made) {
		return;
	}
	std::lock_guard<std::mutex> guard(mutex_);
	remember(made);
}

ErodedDetail::StatePtr ErodedDetail::state(TileKey p_key, const Context &p_context) const {
	if (StatePtr kept = remembered(p_key)) {
		return kept;
	}
	return making_.get(p_key.bits, [&]() -> StatePtr {
		// made by another thread since the look above
		if (StatePtr kept = remembered(p_key)) {
			return kept;
		}
		const StatePtr made = make_level(p_key, p_context, nullptr);
		if (!made) {
			return nullptr;
		}
		std::lock_guard<std::mutex> guard(mutex_);
		remember(made);
		return made;
	});
}

ErodedDetail::StatePtr ErodedDetail::remembered(TileKey p_key) const {
	std::lock_guard<std::mutex> guard(mutex_);
	auto it = states_.find(p_key.bits);
	if (it == states_.end()) {
		return nullptr;
	}
	lru_.splice(lru_.begin(), lru_, it->second.lru);
	return it->second.state;
}

// Under mutex_.
void ErodedDetail::remember(const StatePtr &p_state) const {
	if (states_.count(p_state->key.bits)) {
		return;
	}
	lru_.push_front(p_state->key.bits);
	states_.emplace(p_state->key.bits, Remembered{ p_state, lru_.begin() });
	while (states_.size() > STATE_CACHE_TILES) {
		states_.erase(lru_.back());
		lru_.pop_back();
	}
}

// Level p_key's state, and (with r_tile) its share of the ground added.
ErodedDetail::StatePtr ErodedDetail::make_level(TileKey p_key, const Context &p_context, HeightTile *r_tile) const {
	auto made = std::make_shared<State>();
	made->key = p_key;
	const int level = p_key.level();
	if (level == p_context.pack_level) {
		const HeightTilePtr pack = p_context.produce(p_key);
		if (!pack) {
			return nullptr;
		}
		made->fade = neighbourhood_fade(pack->rho);
		return made;
	}
	if (octaves_at(level) == 0 && resolved_octaves(HILL_LONGEST_M, HILL_OCTAVES, spacing(level)) == 0) {
		return made; // nothing of the detail resolved yet
	}
	const StatePtr parent = state(p_key.parent(), p_context);
	if (!parent) {
		return nullptr;
	}
	if (parent->faces.empty()) {
		start_filter(*made, p_context);
	} else {
		inherit(*made, *parent);
	}
	const LevelShare own = level_share(level);
	const int n = layout_.intervals;
	const int64_t m = int64_t(n) << level;
	parallel_rows(-layout_.border, n + layout_.border, [&](int j) {
		PackTile pack;
		for (int i = -layout_.border; i <= n + layout_.border; ++i) {
			const IVec3 point = fold_lattice(p_key.face(), int64_t(p_key.x()) * n + i, int64_t(p_key.y()) * n + j, m);
			const DVec3 dir = lattice_dir(point, m);
			const size_t k = size_t(layout_.index(i, j));
			double share = 0.0, weights = 0.0;
			for (FaceState &f : made->faces) {
				// every face's state moves on, whether or not it shows here
				const double face = face_share(f, k, frame(f.face, point, m, dir), made->fade[k], made->rugged[k], own);
				const double w = face_weight(f.face, dir);
				share += w * face;
				weights += w;
			}
			if (!r_tile) {
				continue;
			}
			Ground ground;
			const bool dune_level = level == dune_level_ && ground_at(p_key, i, j, p_context, pack, ground);
			r_tile->rho[k] += float(share / weights + (dune_level ? dunes(dir, sand_at(dir, ground)) : 0.0));
		}
	});
	if (r_tile) {
		r_tile->update_bounds(layout_);
	}
	return made;
}

std::vector<float> ErodedDetail::neighbourhood_fade(const std::vector<float> &p_heights) const {
	const int n = layout_.intervals;
	std::vector<float> fade(size_t(layout_.count()), 0.0f);
	for (int j = -1; j <= n + 1; ++j) {
		for (int i = -1; i <= n + 1; ++i) {
			double sum = 0.0, sum_sq = 0.0;
			for (int dj = -1; dj <= 1; ++dj) {
				for (int di = -1; di <= 1; ++di) {
					const double h = p_heights[size_t(layout_.index(i + di, j + dj))];
					sum += h;
					sum_sq += h * h;
				}
			}
			const double mean = sum / 9.0, spread = std::sqrt(std::max(0.0, sum_sq / 9.0 - mean * mean));
			const double h = p_heights[size_t(layout_.index(i, j))];
			fade[size_t(layout_.index(i, j))] = float(std::clamp((h - mean) / (RELIEF_SHARE * spread + LEAST_RELIEF_M), -1.0, 1.0));
		}
	}
	return fade;
}

// The first level with filter octaves: every sample's ground from the pack,
// and the filter's starting state in each face's pattern.
void ErodedDetail::start_filter(State &r_state, const Context &p_context) const {
	const int n = layout_.intervals;
	const int64_t m = int64_t(n) << r_state.key.level();
	const size_t count = size_t(layout_.count());
	r_state.fade.assign(count, 0.0f);
	r_state.rugged.assign(count, 0.0f);
	for (int face : faces_near(r_state.key)) {
		FaceState f;
		f.face = face;
		for (std::vector<float> &field : f.fields) {
			field.assign(count, 0.0f);
		}
		r_state.faces.push_back(std::move(f));
	}
	parallel_rows(-layout_.border, n + layout_.border, [&](int j) {
		PackTile pack;
		for (int i = -layout_.border; i <= n + layout_.border; ++i) {
			Ground ground;
			if (!ground_at(r_state.key, i, j, p_context, pack, ground)) {
				continue;
			}
			const IVec3 point = fold_lattice(r_state.key.face(), int64_t(r_state.key.x()) * n + i, int64_t(r_state.key.y()) * n + j, m);
			const size_t k = size_t(layout_.index(i, j));
			r_state.fade[k] = float(ground.fade);
			r_state.rugged[k] = float(ruggedness(ground));
			for (FaceState &f : r_state.faces) {
				f.set(k, filter_start(frame(f.face, point, m, ground.dir), ground, r_state.rugged[k]));
			}
		}
	});
}

// The parent's state, subdivided, for the faces this tile keeps.
void ErodedDetail::inherit(State &r_state, const State &p_parent) const {
	const int quadrant = quadrant_of(r_state.key);
	r_state.fade = subdivided(p_parent.key, p_parent.fade, layout_, quadrant);
	r_state.rugged = subdivided(p_parent.key, p_parent.rugged, layout_, quadrant);
	for (int face : faces_near(r_state.key)) {
		auto from = std::find_if(p_parent.faces.begin(), p_parent.faces.end(), [face](const FaceState &p_f) { return p_f.face == face; });
		if (from == p_parent.faces.end()) {
			continue; // the parent's wider keep reaches every face a child needs
		}
		FaceState child;
		child.face = face;
		for (int f = 0; f < FaceState::FIELD_COUNT; ++f) {
			child.fields[f] = subdivided(p_parent.key, from->fields[f], layout_, quadrant);
		}
		r_state.faces.push_back(std::move(child));
	}
}

// How rugged the ground is: hill country's patches, and steep pack.
double ErodedDetail::ruggedness(const Ground &p_ground) const {
	const double patch = smoothstep(RUGGED_PATCH_NOISE[0], RUGGED_PATCH_NOISE[1],
			noise_at(p_ground.dir * r_ref_, RUGGED_PATCH_WAVELENGTH_M, RUGGED_NOISE_OFFSET));
	const double steep = smoothstep(RUGGED_PACK_SLOPE[0], RUGGED_PACK_SLOPE[1], length(p_ground.gradient));
	return LEAST_RUGGED + (1.0 - LEAST_RUGGED) * std::max(patch, steep);
}

// The filter's state before its first octave: it follows the pack's slope,
// the hills and the broad uneven ground, and cuts as deep as all of it allows.
ErosionFilterState ErodedDetail::filter_start(const Frame &p_frame, const Ground &p_ground, double p_rugged) const {
	HeightAndSlope broad = rough_ground(p_frame.x_m, p_frame.y_m, BROAD_LONGEST_M, 0, BROAD_OCTAVES - 1, ROUGH_RELIEF, ROUGH_SEED, GroundShape::ROLLING);
	const HeightAndSlope hills = rough_ground(p_frame.x_m, p_frame.y_m, HILL_LONGEST_M, 0, HILL_OCTAVES - 1, HILL_RELIEF, HILL_SEED, GroundShape::RIDGED);
	broad.slope_x += p_rugged * hills.slope_x;
	broad.slope_y += p_rugged * hills.slope_y;
	const HeightAndSlope fine =
			rough_ground(p_frame.x_m, p_frame.y_m, FINE_LONGEST_M, 0, FINE_OCTAVES - 1, FINE_ROUGH_RELIEF, FINE_ROUGH_SEED, GroundShape::ROLLING);
	const double steer_x = dot(p_ground.gradient, p_frame.axis_x) + broad.slope_x / p_frame.stretch_x;
	const double steer_y = dot(p_ground.gradient, p_frame.axis_y) + broad.slope_y / p_frame.stretch_y;
	const double steepness = exact::hypot(steer_x + fine.slope_x / p_frame.stretch_x, steer_y + fine.slope_y / p_frame.stretch_y);
	return erosion_filter_start(steer_x, steer_y, steepness, p_ground.fade, FILTER);
}

// What level p_level newly resolves.
ErodedDetail::LevelShare ErodedDetail::level_share(int p_level) const {
	LevelShare share;
	const int before = octaves_at(p_level - 1), now = octaves_at(p_level);
	for (int octave = before; octave < now; ++octave) {
		share.octaves.push_back(erosion_filter_octave_at(octave, FILTER));
	}
	share.magnitude_m = erosion_filter_magnitude(now, FILTER) - erosion_filter_magnitude(before, FILTER);
	const double was = spacing(p_level - 1), is = spacing(p_level);
	share.broad[0] = resolved_octaves(BROAD_LONGEST_M, BROAD_OCTAVES, was);
	share.broad[1] = resolved_octaves(BROAD_LONGEST_M, BROAD_OCTAVES, is) - 1;
	share.fine[0] = resolved_octaves(FINE_LONGEST_M, FINE_OCTAVES, was);
	share.fine[1] = resolved_octaves(FINE_LONGEST_M, FINE_OCTAVES, is) - 1;
	share.hills[0] = resolved_octaves(HILL_LONGEST_M, HILL_OCTAVES, was);
	share.hills[1] = resolved_octaves(HILL_LONGEST_M, HILL_OCTAVES, is) - 1;
	return share;
}

// One face pattern's share of a level's ground at sample p_k: the filter
// octaves and roughness octaves the level newly resolves. Where the ground
// is too gentle to gully the filter only lifts peaks and sinks valleys:
// that is taken back, so the ground keeps the pack's height.
double ErodedDetail::face_share(FaceState &r_face, size_t p_k, const Frame &p_frame, double p_fade, double p_rugged, const LevelShare &p_share) const {
	ErosionFilterState s = r_face.get(p_k);
	for (const ErosionOctave &octave : p_share.octaves) {
		erosion_filter_octave(s, p_frame.x_m, p_frame.y_m, octave, FILTER);
	}
	r_face.set(p_k, s);
	double rough = 0.0;
	if (p_share.broad[0] <= p_share.broad[1]) {
		rough += rough_ground(p_frame.x_m, p_frame.y_m, BROAD_LONGEST_M, p_share.broad[0], p_share.broad[1], ROUGH_RELIEF, ROUGH_SEED, GroundShape::ROLLING).height_m;
	}
	if (p_share.fine[0] <= p_share.fine[1]) {
		rough += rough_ground(p_frame.x_m, p_frame.y_m, FINE_LONGEST_M, p_share.fine[0], p_share.fine[1], FINE_ROUGH_RELIEF, FINE_ROUGH_SEED, GroundShape::ROLLING)
						 .height_m;
	}
	if (p_share.hills[0] <= p_share.hills[1]) {
		rough += p_rugged * rough_ground(p_frame.x_m, p_frame.y_m, HILL_LONGEST_M, p_share.hills[0], p_share.hills[1], HILL_RELIEF, HILL_SEED, GroundShape::RIDGED)
									 .height_m;
	}
	const double unlift = p_fade * p_share.magnitude_m * s.flat_share;
	return s.height_m + rough - unlift;
}

// The pack's slope and fade target at sample (p_i, p_j) of a finer tile,
// by Catmull-Rom over the pack tile holding its canonical sample.
bool ErodedDetail::ground_at(TileKey p_key, int p_i, int p_j, const Context &p_context, PackTile &r_pack, Ground &r_ground) const {
	const int n = layout_.intervals, level = p_key.level();
	const int64_t m = int64_t(n) << level;
	const IVec3 point = fold_lattice(p_key.face(), int64_t(p_key.x()) * n + p_i, int64_t(p_key.y()) * n + p_j, m);
	const FaceSample sample = canonical_sample(point, m);
	r_ground.dir = lattice_dir(point, m);
	const double per_pack = double(int64_t(1) << (level - p_context.pack_level));
	const double gx = double(sample.gi) / per_pack, gy = double(sample.gj) / per_pack;
	const int64_t tiles = int64_t(1) << p_context.pack_level;
	const int64_t tx = std::min(int64_t(gx) / n, tiles - 1), ty = std::min(int64_t(gy) / n, tiles - 1);
	const TileKey pack_key = TileKey::make(sample.face, p_context.pack_level, uint32_t(tx), uint32_t(ty));
	if (!r_pack.tile || r_pack.key != pack_key) {
		r_pack = { pack_key, p_context.produce(pack_key), state(pack_key, p_context) };
	}
	const HeightTilePtr &pack = r_pack.tile;
	const StatePtr &pack_state = r_pack.state;
	if (!pack || !pack_state) {
		return false;
	}
	const double x = gx - double(tx * n), y = gy - double(ty * n);
	const int i0 = std::min(int(x), n - 1), j0 = std::min(int(y), n - 1);
	const double fx = x - i0, fy = y - j0;
	double rows[4], row_slopes[4], fades[4];
	for (int b = 0; b < 4; ++b) {
		auto h = [&](int a) { return double(pack->rho[size_t(layout_.index(i0 - 1 + a, j0 - 1 + b))]); };
		auto f = [&](int a) { return double(pack_state->fade[size_t(layout_.index(i0 - 1 + a, j0 - 1 + b))]); };
		rows[b] = catmull_rom(h(0), h(1), h(2), h(3), fx);
		row_slopes[b] = catmull_rom_slope(h(0), h(1), h(2), h(3), fx);
		fades[b] = catmull_rom(f(0), f(1), f(2), f(3), fx);
	}
	r_ground.fade = std::clamp(catmull_rom(fades[0], fades[1], fades[2], fades[3], fy), -1.0, 1.0);
	// per pack sample to per unit of unwarped face coordinate
	const double pack_m = double(int64_t(n) << p_context.pack_level);
	const double h_cx = catmull_rom(row_slopes[0], row_slopes[1], row_slopes[2], row_slopes[3], fy) * pack_m / 2.0;
	const double h_cy = catmull_rom_slope(rows[0], rows[1], rows[2], rows[3], fy) * pack_m / 2.0;
	// the tangent gradient g with g.Tx = h_cx and g.Ty = h_cy
	DVec3 tx_m, ty_m;
	face_tangents(sample.face, r_ground.dir, r_ref_, tx_m, ty_m);
	const double xx = dot(tx_m, tx_m), xy = dot(tx_m, ty_m), yy = dot(ty_m, ty_m);
	const double det = xx * yy - xy * xy;
	const double a = (h_cx * yy - h_cy * xy) / det, b = (h_cy * xx - h_cx * xy) / det;
	r_ground.gradient = tx_m * a + ty_m * b;
	return true;
}

// A lattice point on the face has its unwarped coordinates exactly; one
// off it (on a neighbour, within the blend) is projected.
ErodedDetail::Frame ErodedDetail::frame(int p_face, const IVec3 &p_point, int64_t p_m, const DVec3 &p_dir) const {
	const FaceAxes &axes = face_axes(p_face);
	const bool on_face = dot(axes.f, p_point) == p_m;
	const double depth = dot(cast<double>(axes.f), p_dir);
	const double cx = on_face ? double(dot(axes.u, p_point)) / double(p_m) : exact::atan(dot(cast<double>(axes.u), p_dir) / depth) / QUARTER_PI;
	const double cy = on_face ? double(dot(axes.v, p_point)) / double(p_m) : exact::atan(dot(cast<double>(axes.v), p_dir) / depth) / QUARTER_PI;
	const double face_metres = r_ref_ * QUARTER_PI; // per unit of c
	DVec3 tx, ty;
	face_tangents(p_face, p_dir, r_ref_, tx, ty);
	const double lx = length(tx), ly = length(ty);
	return { (cx + 1.0) * face_metres, (cy + 1.0) * face_metres, lx / face_metres, ly / face_metres, tx * (1.0 / lx), ty * (1.0 / ly) };
}

// Faces whose pattern this tile, or any finer tile within it, may blend.
std::vector<int> ErodedDetail::faces_near(TileKey p_key) const {
	const double keep = (FACE_BLEND_M + FACE_KEEP_SAMPLES * spacing(p_key.level())) / r_ref_;
	bool near[FACE_COUNT] = {};
	// every FACE_TEST_STRIDE-th row and column, and the last
	std::vector<int> tested;
	for (int t = -layout_.border; t < layout_.intervals + layout_.border; t += FACE_TEST_STRIDE) {
		tested.push_back(t);
	}
	tested.push_back(layout_.intervals + layout_.border);
	for (int j : tested) {
		for (int i : tested) {
			const DVec3 d = dir_at(p_key, i, j);
			const double along[3] = { std::fabs(d.x), std::fabs(d.y), std::fabs(d.z) }, sign[3] = { d.x, d.y, d.z };
			const double most = std::max({ along[0], along[1], along[2] });
			for (int axis = 0; axis < 3; ++axis) {
				if (along[axis] >= most - keep) {
					near[axis * 2 + (sign[axis] < 0.0 ? 1 : 0)] = true;
				}
			}
		}
	}
	std::vector<int> faces;
	for (int face = 0; face < FACE_COUNT; ++face) {
		if (near[face]) {
			faces.push_back(face);
		}
	}
	return faces;
}

// A face's share of the blend at p_dir (after the Unity port of the
// filter): 1 well inside it, falling to 0 FACE_BLEND_M past its edge.
double ErodedDetail::face_weight(int p_face, const DVec3 &p_dir) const {
	const int axis = p_face / 2;
	const double sign[3] = { p_dir.x, p_dir.y, p_dir.z };
	if ((sign[axis] < 0.0) != (p_face % 2 == 1)) {
		return 0.0;
	}
	const double along[3] = { std::fabs(p_dir.x), std::fabs(p_dir.y), std::fabs(p_dir.z) };
	const double most = std::max({ along[0], along[1], along[2] });
	return smoothstep(most - FACE_BLEND_M / r_ref_, most, along[axis]);
}

double ErodedDetail::sand_at(const DVec3 &p_dir, const Ground &p_ground) const {
	return (1.0 - smoothstep(SAND_FLAT_SLOPE[0], SAND_FLAT_SLOPE[1], length(p_ground.gradient))) *
			(1.0 - smoothstep(SAND_LOW_FADE[0], SAND_LOW_FADE[1], p_ground.fade)) *
			smoothstep(-0.1, 0.2, noise_at(p_dir * r_ref_, SAND_WAVELENGTH_M, 0.0)) *
			(1.0 - smoothstep(WIND_POLE_DOT[0], WIND_POLE_DOT[1], std::fabs(dot(p_dir, WIND_AXIS))));
}

double ErodedDetail::dunes(const DVec3 &p_dir, double p_sand) const {
	if (p_sand <= 0.0) {
		return 0.0;
	}
	const DVec3 metres = p_dir * r_ref_;
	const double bend = CREST_BEND_M *
			(noise_at(metres, CREST_BEND_WAVELENGTH_M, 11.0) + 0.5 * noise_at(metres, 0.4 * CREST_BEND_WAVELENGTH_M, 23.0));
	const double phase = (r_ref_ * dot(p_dir, WIND_AXIS) + bend) / DUNE_WAVELENGTH_M;
	const double frac = phase - std::floor(phase);
	// gentle stoss side, steep lee face, crest and trough rounded
	const double profile = frac < DUNE_STOSS_SHARE ? smoothstep(0.0, DUNE_STOSS_SHARE, frac) : 1.0 - smoothstep(DUNE_STOSS_SHARE, 1.0, frac);
	const double crest = smoothstep(-0.25, 0.15, noise_at(metres, CREST_BREAK_WAVELENGTH_M, 37.0));
	return p_sand * crest * DUNE_HEIGHT_TO_WAVELENGTH * DUNE_WAVELENGTH_M * (profile - 0.5);
}

} // namespace regolith
