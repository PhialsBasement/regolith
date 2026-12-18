// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/volume_edits.hpp"

#include <algorithm>
#include <cmath>

namespace regolith {

namespace {

// A chunk's samples run from one voxel before it to one past its far
// side: the cells around its own edges, and their gradients.
constexpr int SAMPLE_FIRST = -1;
constexpr int SAMPLES = CHUNK_CELLS + 3;
constexpr int CELLS = SAMPLES - 1;
// change(): the edit's volume is counted on a lattice this fine (m)
constexpr double COUNT_STEP_M = 0.5;
// clearance(): the march's step and reach (m)
constexpr double MARCH_STEP_M = 0.5;
constexpr double MARCH_REACH_M = 64.0;
// sun_blocked(): the ray starts off the ground it stands on, and steps
// through the edited chunks (m)
constexpr double SUN_START_M = 0.5;
constexpr double SUN_STEP_M = 1.0;
constexpr double SUN_REACH_M = 512.0;
// first_solid(): the march's step (m)
constexpr double SOLID_STEP_M = 1.0;
// sky: how far a ray looks for rock overhead (m), its step, and the
// light left under rock that the tilted rays see out of
constexpr double SKY_REACH_M = 48.0;
constexpr double SKY_STEP_M = 1.0;
constexpr float COVERED_SKY = 0.25f;
constexpr int64_t KEY_BIAS = CHUNK_COORD_LIMIT;
constexpr int KEY_BITS = 21;

double smoothstep(double p_a, double p_b, double p_x) {
	const double t = std::clamp((p_x - p_a) / (p_b - p_a), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

bool finite(const DVec3 &p_v) {
	return std::isfinite(p_v.x) && std::isfinite(p_v.y) && std::isfinite(p_v.z);
}

// How far an edit changes the density: a voxel past its sphere, so the
// surface crossings next to it still interpolate the edited values.
double reach(const VolumeEdit &p_edit) {
	return p_edit.radius + VOXEL_M;
}

double apply_edit(const VolumeEdit &p_edit, const DVec3 &p_point, double p_density) {
	const double d = length(p_point - p_edit.centre);
	if (d >= reach(p_edit)) {
		return p_density;
	}
	switch (p_edit.kind) {
		case VolumeEditKind::DIG:
			return std::min(p_density, d - p_edit.radius);
		case VolumeEditKind::FILL:
			return std::max(p_density, p_edit.radius - d);
		case VolumeEditKind::PLANE: {
			const double plane = -dot(p_point - p_edit.centre, p_edit.normal);
			const double falloff = std::min(VOXEL_M, p_edit.radius);
			const double w = p_edit.strength * (1.0 - smoothstep(p_edit.radius - falloff, p_edit.radius, d));
			return p_density + (plane - p_density) * w;
		}
	}
	return p_density;
}

double base_density(const DVec3 &p_point, const SurfaceRadius &p_surface) {
	const double r = length(p_point);
	return p_surface(p_point / r) - r;
}

int64_t floor_chunk(double p_m) {
	return int64_t(std::floor(p_m / CHUNK_M));
}

// Every chunk whose box lies within p_pad of the edit's reach.
template <typename F>
void for_chunks_near(const VolumeEdit &p_edit, double p_pad, F p_fn) {
	const double r = reach(p_edit) + p_pad;
	const DVec3 c = p_edit.centre;
	for (int64_t z = floor_chunk(c.z - r); z <= floor_chunk(c.z + r); ++z) {
		for (int64_t y = floor_chunk(c.y - r); y <= floor_chunk(c.y + r); ++y) {
			for (int64_t x = floor_chunk(c.x - r); x <= floor_chunk(c.x + r); ++x) {
				p_fn(ChunkCoord{ x, y, z });
			}
		}
	}
}

size_t sample_index(int p_i, int p_j, int p_k) {
	return (size_t(p_k - SAMPLE_FIRST) * SAMPLES + size_t(p_j - SAMPLE_FIRST)) * SAMPLES + size_t(p_i - SAMPLE_FIRST);
}

size_t cell_index(int p_i, int p_j, int p_k) {
	return (size_t(p_k - SAMPLE_FIRST) * CELLS + size_t(p_j - SAMPLE_FIRST)) * CELLS + size_t(p_i - SAMPLE_FIRST);
}

const int CORNER[8][3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 1, 1, 0 }, { 0, 0, 1 }, { 1, 0, 1 }, { 0, 1, 1 }, { 1, 1, 1 } };
// the cell's 12 edges as corner pairs
const int EDGE[12][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 },
	{ 2, 6 }, { 3, 7 } };

// A chunk's samples, read by its mesher.
struct Samples {
	std::vector<double> f;
	double at(int p_i, int p_j, int p_k) const { return f[sample_index(p_i, p_j, p_k)]; }
	bool inside(int p_i, int p_j, int p_k) const {
		return p_i >= SAMPLE_FIRST && p_j >= SAMPLE_FIRST && p_k >= SAMPLE_FIRST && p_i < SAMPLE_FIRST + SAMPLES &&
				p_j < SAMPLE_FIRST + SAMPLES && p_k < SAMPLE_FIRST + SAMPLES;
	}
};

// The surface nets vertex of a cell: the mean of its edges' crossings,
// and the normal out of the solid from the cell's gradient.
bool cell_vertex(const Samples &p_s, int p_i, int p_j, int p_k, DVec3 &r_pos, DVec3 &r_normal) {
	double f[8];
	for (int c = 0; c < 8; ++c) {
		f[c] = p_s.at(p_i + CORNER[c][0], p_j + CORNER[c][1], p_k + CORNER[c][2]);
	}
	DVec3 sum;
	int crossings = 0;
	for (const auto &e : EDGE) {
		const double a = f[e[0]], b = f[e[1]];
		if ((a > 0.0) == (b > 0.0)) {
			continue;
		}
		const double t = a / (a - b);
		const DVec3 pa(CORNER[e[0]][0], CORNER[e[0]][1], CORNER[e[0]][2]);
		const DVec3 pb(CORNER[e[1]][0], CORNER[e[1]][1], CORNER[e[1]][2]);
		sum = sum + pa + (pb - pa) * t;
		++crossings;
	}
	if (crossings == 0) {
		return false;
	}
	r_pos = (DVec3(p_i, p_j, p_k) + sum / double(crossings)) * VOXEL_M;
	const DVec3 gradient((f[1] - f[0] + f[3] - f[2] + f[5] - f[4] + f[7] - f[6]) * 0.25,
			(f[2] - f[0] + f[3] - f[1] + f[6] - f[4] + f[7] - f[5]) * 0.25,
			(f[4] - f[0] + f[5] - f[1] + f[6] - f[2] + f[7] - f[3]) * 0.25);
	const double g = length(gradient);
	r_normal = g > 0.0 ? gradient * (-1.0 / g) : DVec3(0.0, 0.0, 0.0);
	return true;
}

} // namespace

bool valid_edit(const VolumeEdit &p_edit) {
	const double limit = double(CHUNK_COORD_LIMIT - 2) * CHUNK_M;
	if (!finite(p_edit.centre) || !finite(p_edit.normal) || !std::isfinite(p_edit.radius) ||
			!std::isfinite(p_edit.strength)) {
		return false;
	}
	if (std::fabs(p_edit.centre.x) > limit || std::fabs(p_edit.centre.y) > limit || std::fabs(p_edit.centre.z) > limit) {
		return false;
	}
	if (p_edit.radius <= 0.0 || p_edit.radius > MAX_EDIT_RADIUS_M) {
		return false;
	}
	if (p_edit.kind == VolumeEditKind::PLANE) {
		return std::fabs(length(p_edit.normal) - 1.0) < 1e-6 && p_edit.strength >= 0.0 && p_edit.strength <= 1.0;
	}
	return p_edit.kind == VolumeEditKind::DIG || p_edit.kind == VolumeEditKind::FILL;
}

uint64_t ChunkCoord::key() const {
	const uint64_t mask = (uint64_t(1) << KEY_BITS) - 1;
	return (uint64_t(x + KEY_BIAS) & mask) | ((uint64_t(y + KEY_BIAS) & mask) << KEY_BITS) |
			((uint64_t(z + KEY_BIAS) & mask) << (2 * KEY_BITS));
}

ChunkCoord ChunkCoord::from_key(uint64_t p_key) {
	const uint64_t mask = (uint64_t(1) << KEY_BITS) - 1;
	return { int64_t(p_key & mask) - KEY_BIAS, int64_t((p_key >> KEY_BITS) & mask) - KEY_BIAS,
		int64_t((p_key >> (2 * KEY_BITS)) & mask) - KEY_BIAS };
}

ChunkCoord ChunkCoord::of(const DVec3 &p_point) {
	return { floor_chunk(p_point.x), floor_chunk(p_point.y), floor_chunk(p_point.z) };
}

VolumeEdits::VolumeEdits(double p_margin_m) :
		margin_m_(std::max(p_margin_m, VOXEL_M)) {}

bool VolumeEdits::add(const VolumeEdit &p_edit, VolumeChange &r_change) {
	r_change = VolumeChange();
	if (!valid_edit(p_edit)) {
		return false;
	}
	const uint32_t index = uint32_t(edits_.size());
	edits_.push_back(p_edit);
	// a chunk's samples reach a voxel past its box on every side
	for_chunks_near(p_edit, VOXEL_M, [&](const ChunkCoord &p_c) {
		near_[p_c.key()].push_back(index);
		r_change.remeshed.push_back(p_c);
	});
	for_chunks_near(p_edit, margin_m_, [&](const ChunkCoord &p_c) {
		if (!edited_.insert(p_c.key()).second) {
			return;
		}
		r_change.added.push_back(p_c);
		if (near_.count(p_c.key()) == 0) {
			r_change.remeshed.push_back(p_c);
		}
	});
	return true;
}

void VolumeEdits::clear() {
	edits_.clear();
	near_.clear();
	edited_.clear();
}

bool VolumeEdits::masked(const DVec3 &p_point) const {
	static const DVec3 STEPS[7] = { { 0, 0, 0 }, { VOXEL_M, 0, 0 }, { -VOXEL_M, 0, 0 }, { 0, VOXEL_M, 0 }, { 0, -VOXEL_M, 0 },
		{ 0, 0, VOXEL_M }, { 0, 0, -VOXEL_M } };
	for (const DVec3 &s : STEPS) {
		if (!edited(ChunkCoord::of(p_point + s))) {
			return false;
		}
	}
	return true;
}

const std::vector<uint32_t> &VolumeEdits::edits_near(const ChunkCoord &p_chunk) const {
	static const std::vector<uint32_t> none;
	const auto it = near_.find(p_chunk.key());
	return it == near_.end() ? none : it->second;
}

double VolumeEdits::apply_edits(const DVec3 &p_point, double p_density, const std::vector<uint32_t> &p_list) const {
	for (uint32_t i : p_list) {
		p_density = apply_edit(edits_[i], p_point, p_density);
	}
	return p_density;
}

double VolumeEdits::density(const DVec3 &p_point, const SurfaceRadius &p_surface) const {
	return apply_edits(p_point, base_density(p_point, p_surface), edits_near(ChunkCoord::of(p_point)));
}

double VolumeEdits::change(const VolumeEdit &p_edit, const SurfaceRadius &p_surface) const {
	if (!valid_edit(p_edit)) {
		return 0.0;
	}
	const double r = reach(p_edit);
	const DVec3 lo(std::floor((p_edit.centre.x - r) / COUNT_STEP_M), std::floor((p_edit.centre.y - r) / COUNT_STEP_M),
			std::floor((p_edit.centre.z - r) / COUNT_STEP_M));
	const int n = int(std::ceil(2.0 * r / COUNT_STEP_M)) + 1;
	auto solid = [](double p_f) { return std::clamp(p_f / COUNT_STEP_M + 0.5, 0.0, 1.0); };
	double cells = 0.0;
	for (int k = 0; k <= n; ++k) {
		for (int j = 0; j <= n; ++j) {
			for (int i = 0; i <= n; ++i) {
				const DVec3 p = (lo + DVec3(i, j, k)) * COUNT_STEP_M;
				const double before = density(p, p_surface);
				cells += solid(apply_edit(p_edit, p, before)) - solid(before);
			}
		}
	}
	return cells * COUNT_STEP_M * COUNT_STEP_M * COUNT_STEP_M;
}

bool VolumeEdits::sun_blocked(const DVec3 &p_point, const DVec3 &p_to_sun, const SurfaceRadius &p_surface) const {
	for (double t = SUN_START_M; t <= SUN_REACH_M; t += SUN_STEP_M) {
		const DVec3 p = p_point + p_to_sun * t;
		if (edited(ChunkCoord::of(p))) {
			if (density(p, p_surface) > 0.0) {
				return true;
			}
			continue;
		}
		if (base_density(p, p_surface) > 0.0) {
			return true;
		}
		return false;
	}
	return false;
}

double VolumeEdits::first_solid(const DVec3 &p_from, const DVec3 &p_to, const SurfaceRadius &p_surface) const {
	const double len = length(p_to - p_from);
	if (!(len > 0.0)) {
		return std::nan("");
	}
	const int steps = int(std::ceil(len / SOLID_STEP_M));
	double prev = density(p_from, p_surface);
	if (prev > 0.0) {
		return 0.0;
	}
	for (int k = 1; k <= steps; ++k) {
		const double t = double(k) / steps;
		const double f = density(p_from + (p_to - p_from) * t, p_surface);
		if (f > 0.0) {
			// the surface between the samples, where the density crosses 0
			return t - (1.0 / steps) * f / (f - prev);
		}
		prev = f;
	}
	return std::nan("");
}

double VolumeEdits::clearance(const DVec3 &p_point, const DVec3 &p_up, const SurfaceRadius &p_surface) const {
	if (!edited(ChunkCoord::of(p_point)) && !edited(ChunkCoord::of(p_point - p_up * CHUNK_M))) {
		return std::nan("");
	}
	const double start = density(p_point, p_surface);
	// in the open: down to the ground; in the ground: up out of it
	const DVec3 step = p_up * (start > 0.0 ? MARCH_STEP_M : -MARCH_STEP_M);
	double prev = start;
	for (double moved = MARCH_STEP_M; moved <= MARCH_REACH_M; moved += MARCH_STEP_M) {
		const double f = density(p_point + step * (moved / MARCH_STEP_M), p_surface);
		if ((f > 0.0) == (start > 0.0)) {
			prev = f;
			continue;
		}
		const double at = moved - MARCH_STEP_M + MARCH_STEP_M * prev / (prev - f);
		return start > 0.0 ? -at : at;
	}
	return std::nan("");
}

namespace {

// The sky over a vertex: open straight up, or what of it the tilted
// rays see from under rock. Inside the chunk the rays read its samples,
// past it the whole field; straight up, past the edited chunks and over
// the generated ground, nothing more can cover it.
class SkyProbe {
public:
	SkyProbe(const Samples &p_s, const DVec3 &p_origin, const VolumeEdits &p_edits, const SurfaceRadius &p_surface) :
			s_(p_s), origin_(p_origin), edits_(p_edits), surface_(p_surface) {
		up_ = normalize(p_origin + DVec3(1, 1, 1) * (CHUNK_M * 0.5));
		const DVec3 side = std::fabs(up_.z) < 0.9 ? DVec3(0, 0, 1) : DVec3(1, 0, 0);
		east_ = normalize(cross(side, up_));
		north_ = cross(up_, east_);
	}

	float sky(const DVec3 &p_local, const DVec3 &p_normal) const {
		const DVec3 from = p_local + p_normal * VOXEL_M;
		if (open(from, up_, true)) {
			return 1.0f;
		}
		const DVec3 tilted[4] = { up_ + east_, up_ - east_, up_ + north_, up_ - north_ };
		int seen = 0;
		for (const DVec3 &d : tilted) {
			seen += open(from, normalize(d), false) ? 1 : 0;
		}
		return COVERED_SKY * float(seen) / 4.0f;
	}

private:
	bool open(const DVec3 &p_from, const DVec3 &p_dir, bool p_straight_up) const {
		for (double t = 0.0; t <= SKY_REACH_M; t += SKY_STEP_M) {
			const DVec3 local = p_from + p_dir * t;
			const int i = int(std::lround(local.x / VOXEL_M)), j = int(std::lround(local.y / VOXEL_M)),
					  k = int(std::lround(local.z / VOXEL_M));
			if (s_.inside(i, j, k)) {
				if (s_.at(i, j, k) > 0.0) {
					return false;
				}
				continue;
			}
			const DVec3 p = origin_ + local;
			if (edits_.edited(ChunkCoord::of(p))) {
				if (edits_.density(p, surface_) > 0.0) {
					return false;
				}
				continue;
			}
			if (base_density(p, surface_) > 0.0) {
				return false;
			}
			if (p_straight_up) {
				return true;
			}
		}
		return true;
	}

	const Samples &s_;
	DVec3 origin_;
	const VolumeEdits &edits_;
	const SurfaceRadius &surface_;
	DVec3 up_, east_, north_;
};

// Quads across every sign change on the edges that start in the chunk
// itself: each lattice edge belongs to one chunk, so meshes meet.
void connect_quads(const Samples &p_s, const std::vector<int32_t> &p_vertex_of, ChunkMesh &r_mesh) {
	for (int k = 0; k < CHUNK_CELLS; ++k) {
		for (int j = 0; j < CHUNK_CELLS; ++j) {
			for (int i = 0; i < CHUNK_CELLS; ++i) {
				const int at[3] = { i, j, k };
				for (int axis = 0; axis < 3; ++axis) {
					int to[3] = { i, j, k };
					++to[axis];
					const bool solid_start = p_s.at(i, j, k) > 0.0;
					if (solid_start == (p_s.at(to[0], to[1], to[2]) > 0.0)) {
						continue;
					}
					// the four cells round the edge, counter-clockwise about
					// +axis (u x v = axis)
					const int u = (axis + 1) % 3, v = (axis + 2) % 3;
					int32_t quad[4];
					const int du[4] = { -1, 0, 0, -1 }, dv[4] = { -1, -1, 0, 0 };
					for (int q = 0; q < 4; ++q) {
						int c[3] = { at[0], at[1], at[2] };
						c[u] += du[q];
						c[v] += dv[q];
						quad[q] = p_vertex_of[cell_index(c[0], c[1], c[2])];
					}
					// facing +axis when the solid is behind it, else reversed
					const int order[2][4] = { { 0, 1, 2, 3 }, { 0, 3, 2, 1 } };
					const int *o = order[solid_start ? 0 : 1];
					r_mesh.indices.insert(r_mesh.indices.end(), { uint32_t(quad[o[0]]), uint32_t(quad[o[1]]), uint32_t(quad[o[2]]),
																	 uint32_t(quad[o[0]]), uint32_t(quad[o[2]]), uint32_t(quad[o[3]]) });
				}
			}
		}
	}
}

} // namespace

ChunkMesh VolumeEdits::mesh(const ChunkCoord &p_chunk, const SurfaceRadius &p_surface) const {
	ChunkMesh out;
	out.origin = p_chunk.origin();
	const std::vector<uint32_t> &list = edits_near(p_chunk);
	std::vector<double> &ground = ground_[p_chunk.key()];
	const bool sampled = !ground.empty();
	ground.resize(size_t(SAMPLES) * SAMPLES * SAMPLES);
	Samples s;
	s.f.resize(ground.size());
	for (int k = SAMPLE_FIRST; k < SAMPLE_FIRST + SAMPLES; ++k) {
		for (int j = SAMPLE_FIRST; j < SAMPLE_FIRST + SAMPLES; ++j) {
			for (int i = SAMPLE_FIRST; i < SAMPLE_FIRST + SAMPLES; ++i) {
				const DVec3 p = out.origin + DVec3(i, j, k) * VOXEL_M;
				const size_t at = sample_index(i, j, k);
				if (!sampled) {
					ground[at] = base_density(p, p_surface);
				}
				s.f[at] = apply_edits(p, ground[at], list);
			}
		}
	}
	const SkyProbe probe(s, out.origin, *this, p_surface);
	std::vector<int32_t> vertex_of(size_t(CELLS) * CELLS * CELLS, -1);
	for (int k = SAMPLE_FIRST; k < SAMPLE_FIRST + CELLS; ++k) {
		for (int j = SAMPLE_FIRST; j < SAMPLE_FIRST + CELLS; ++j) {
			for (int i = SAMPLE_FIRST; i < SAMPLE_FIRST + CELLS; ++i) {
				DVec3 pos, normal;
				if (!cell_vertex(s, i, j, k, pos, normal)) {
					continue;
				}
				vertex_of[cell_index(i, j, k)] = int32_t(out.vertices.size());
				out.vertices.push_back(FVec3(float(pos.x), float(pos.y), float(pos.z)));
				out.normals.push_back(FVec3(float(normal.x), float(normal.y), float(normal.z)));
				out.sky.push_back(probe.sky(pos, normal));
			}
		}
	}
	connect_quads(s, vertex_of, out);
	return out;
}

} // namespace regolith
