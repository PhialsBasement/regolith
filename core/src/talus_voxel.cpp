// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_voxel.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <unordered_map>

namespace regolith::talus {

namespace {

// rays traced per voxel, and the sets of them voxels take in turn
constexpr uint32_t RAYS_PER_VOXEL = 64;
constexpr uint32_t RAY_VARIATIONS = 64;
// scales under this share of the largest are zero: numerical dust, not shape
constexpr double ZERO_SCALE_SHARE = 1e-6;

struct VoxelHash {
	size_t operator()(const VoxelKey &p_k) const {
		return size_t(uint32_t(p_k[0]) * 73856093u ^ uint32_t(p_k[1]) * 19349663u ^ uint32_t(p_k[2]) * 83492791u);
	}
};

// ---- sampling ----

uint32_t reverse_bits(uint32_t p_x) {
	p_x = (p_x << 16) | (p_x >> 16);
	p_x = ((p_x & 0x00ff00ffu) << 8) | ((p_x & 0xff00ff00u) >> 8);
	p_x = ((p_x & 0x0f0f0f0fu) << 4) | ((p_x & 0xf0f0f0f0u) >> 4);
	p_x = ((p_x & 0x33333333u) << 2) | ((p_x & 0xccccccccu) >> 2);
	return ((p_x & 0x55555555u) << 1) | ((p_x & 0xaaaaaaaau) >> 1);
}

uint32_t evolve_seed(uint32_t &r_seed) {
	r_seed = r_seed * 1664525u + 1013904223u;
	return r_seed;
}

// 2D Sobol point p_index, scrambled by a seed that moves on each draw
std::array<double, 2> sobol(uint32_t p_index, uint32_t &r_seed) {
	uint32_t second = 0;
	for (uint32_t v = 1u << 31, i = p_index; i != 0; i >>= 1, v ^= v >> 1) {
		second ^= (i & 1u) ? v : 0u;
	}
	const uint32_t scramble = evolve_seed(r_seed);
	const double scale = 1.0 / 4294967296.0;
	return { double(reverse_bits(p_index) ^ scramble) * scale, double(second ^ reverse_bits(scramble)) * scale };
}

std::array<double, 3> sphere_point(const std::array<double, 2> &p_u) {
	const double z = 1.0 - 2.0 * p_u[0];
	const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
	const double phi = 2.0 * std::numbers::pi * p_u[1];
	return { r * std::cos(phi), r * std::sin(phi), z };
}

std::array<double, 2> disk_point(const std::array<double, 2> &p_u) {
	const double r = std::sqrt(p_u[0]);
	const double theta = 2.0 * std::numbers::pi * p_u[1];
	return { r * std::cos(theta), r * std::sin(theta) };
}

// A ray through a unit voxel at the origin (GenerateRay): a uniform
// direction and a disk offset across it, kept only if it crosses the
// voxel, started where it enters. origin, direction, length.
struct VoxelRay {
	double origin[3], direction[3], length;
};

VoxelRay voxel_ray(uint32_t p_sample, uint32_t &r_seed) {
	while (true) {
		const std::array<double, 3> d = sphere_point(sobol(p_sample, r_seed));
		// [Duff et al. 2017, "Building an Orthonormal Basis, Revisited"]
		const double sign = d[2] >= 0.0 ? 1.0 : -1.0;
		const double a = -1.0 / (sign + d[2]);
		const double b = d[0] * d[1] * a;
		const double tx[3] = { 1.0 + sign * a * d[0] * d[0], sign * b, -sign * d[0] };
		const double ty[3] = { b, sign + a * d[1] * d[1], -d[1] };
		std::array<double, 2> disk = disk_point(sobol(p_sample, r_seed));
		const double reach = 0.5 * std::numbers::sqrt3;
		double o[3];
		for (int k = 0; k < 3; ++k) {
			o[k] = (tx[k] * disk[0] + ty[k] * disk[1]) * reach;
		}
		double t0 = -1e30, t1 = 1e30;
		for (int k = 0; k < 3; ++k) {
			const double inv = 1.0 / (std::fabs(d[k]) < 1e-12 ? std::copysign(1e-12, d[k]) : d[k]);
			const double centre = -o[k] * inv, extent = std::fabs(inv) * 0.5;
			t0 = std::max(t0, centre - extent);
			t1 = std::min(t1, centre + extent);
		}
		if (t0 >= t1) {
			continue;
		}
		VoxelRay ray;
		for (int k = 0; k < 3; ++k) {
			ray.origin[k] = o[k] + d[k] * t0;
			ray.direction[k] = d[k];
		}
		ray.length = t1 - t0;
		return ray;
	}
}

// the rays each voxel variation traces, in voxel units about its centre
const std::vector<VoxelRay> &voxel_rays() {
	static const std::vector<VoxelRay> rays = [] {
		std::vector<VoxelRay> out;
		for (uint32_t i = 0; i < RAYS_PER_VOXEL * RAY_VARIATIONS; ++i) {
			uint32_t seed = 0;
			out.push_back(voxel_ray(reverse_bits(i), seed));
		}
		return out;
	}();
	return rays;
}

// ---- the normal distribution (SGGX) ----

struct Sggx {
	double xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;

	// in double: float products break n n^T's rank and fake a spread
	void add(const float p_n[3]) {
		const double x = p_n[0], y = p_n[1], z = p_n[2];
		xx += x * x;
		yy += y * y;
		zz += z * z;
		xy += x * y;
		xz += x * z;
		yz += y * z;
	}
	void scale(double p_s) {
		for (double *v : { &xx, &yy, &zz, &xy, &xz, &yz }) {
			*v *= p_s;
		}
	}
	// sqrt(w^T S w)
	double projected_area(const double p_w[3]) const {
		const double x = p_w[0] * xx + p_w[1] * xy + p_w[2] * xz;
		const double y = p_w[0] * xy + p_w[1] * yy + p_w[2] * yz;
		const double z = p_w[0] * xz + p_w[1] * yz + p_w[2] * zz;
		return std::sqrt(std::max(0.0, p_w[0] * x + p_w[1] * y + p_w[2] * z));
	}
};

Sggx blend(const Sggx &p_a, double p_wa, const Sggx &p_b, double p_wb) {
	Sggx s;
	s.xx = p_a.xx * p_wa + p_b.xx * p_wb;
	s.yy = p_a.yy * p_wa + p_b.yy * p_wb;
	s.zz = p_a.zz * p_wa + p_b.zz * p_wb;
	s.xy = p_a.xy * p_wa + p_b.xy * p_wb;
	s.xz = p_a.xz * p_wa + p_b.xz * p_wb;
	s.yz = p_a.yz * p_wa + p_b.yz * p_wb;
	return s;
}

// Jacobi eigen decomposition of a symmetric 3x3: values, and vectors as columns of r_v
void eigen_solve(const Sggx &p_s, double r_values[3], double r_v[3][3]) {
	double a[3][3] = { { p_s.xx, p_s.xy, p_s.xz }, { p_s.xy, p_s.yy, p_s.yz }, { p_s.xz, p_s.yz, p_s.zz } };
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 3; ++j) {
			r_v[i][j] = i == j ? 1.0 : 0.0;
		}
	}
	for (int sweep = 0; sweep < 32; ++sweep) {
		const double off = std::fabs(a[0][1]) + std::fabs(a[0][2]) + std::fabs(a[1][2]);
		if (off < 1e-14) {
			break;
		}
		for (int p = 0; p < 2; ++p) {
			for (int q = p + 1; q < 3; ++q) {
				if (std::fabs(a[p][q]) < 1e-18) {
					continue;
				}
				const double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
				const double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
				const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
				for (int k = 0; k < 3; ++k) {
					const double akp = a[k][p], akq = a[k][q];
					a[k][p] = c * akp - s * akq;
					a[k][q] = s * akp + c * akq;
				}
				for (int k = 0; k < 3; ++k) {
					const double apk = a[p][k], aqk = a[q][k];
					a[p][k] = c * apk - s * aqk;
					a[q][k] = s * apk + c * aqk;
				}
				for (int k = 0; k < 3; ++k) {
					const double vkp = r_v[k][p], vkq = r_v[k][q];
					r_v[k][p] = c * vkp - s * vkq;
					r_v[k][q] = s * vkp + c * vkq;
				}
			}
		}
	}
	for (int i = 0; i < 3; ++i) {
		r_values[i] = a[i][i];
	}
}

// FitIsotropic: the axis set apart from the two most alike, and the spread
VoxelAttributes fit(const Sggx &p_s) {
	double values[3], v[3][3];
	eigen_solve(p_s, values, v);
	double scale[3];
	for (int k = 0; k < 3; ++k) {
		scale[k] = std::sqrt(std::fabs(values[k]));
	}
	const double largest = std::max({ scale[0], scale[1], scale[2] });
	for (double &x : scale) {
		x = x <= ZERO_SCALE_SHARE * largest ? 0.0 : x;
	}
	double best = 0.0;
	int pair = 0;
	for (int k = 0; k < 3; ++k) {
		const int k1 = (1 << k) & 3;
		const double hi = std::max(scale[k], scale[k1]);
		// two zero scales are as alike as can be (0/0 would be NaN and pick
		// the wrong axis for a perfectly flat surface)
		const double ratio = hi > 0.0 ? std::min(scale[k], scale[k1]) / hi : 1.0;
		if (best < ratio) {
			best = ratio;
			pair = k;
		}
	}
	const int k1 = (1 << pair) & 3, k2 = (1 << k1) & 3;
	const double alpha0 = 0.5 * (scale[pair] + scale[k1]), alpha1 = scale[k2];
	VoxelAttributes out;
	for (int k = 0; k < 3; ++k) {
		out.normal[k] = float(v[k][k2]);
	}
	if (alpha0 > alpha1) {
		out.spread = float(1.0 - 0.5 * alpha1 / alpha0);
	} else {
		out.spread = alpha1 > 0.0 ? float(0.5 * alpha0 / alpha1) : 0.5f;
	}
	return out;
}

// ---- candidate voxels ----

// 2D edge test with a pixel extent and the top-left fill rule (Rasterizer::IsCovered)
bool edge_covers(double p_ex, double p_ey, double p_vx, double p_vy, double p_cx, double p_cy, double p_extent) {
	double b = p_ey * (p_vx - p_cx) - p_ex * (p_vy - p_cy);
	b += std::fabs(p_ey) * p_extent + std::fabs(p_ex) * p_extent;
	const bool top_left = p_ey < 0.0 || (p_ey == 0.0 && p_ex > 0.0);
	return b > 0.0 || (b == 0.0 && top_left);
}

// The triangle (already in voxel units) projected on axes (a, b), the
// third dropped, covers the square of half side p_extent about (cx, cy).
bool covers(const double p_t[3][3], int p_a, int p_b, double p_plane_c, double p_cx, double p_cy, double p_extent) {
	const double sign = p_plane_c >= 0.0 ? 1.0 : -1.0;
	const int next[3] = { 1, 2, 0 };
	for (int k = 0; k < 3; ++k) {
		// edges 12, 20, 01 against vertices 1, 2, 0 (as FTriangle3f)
		const int from = next[k], to = next[next[k]];
		const double ex = sign * (p_t[from][p_a] - p_t[to][p_a]), ey = sign * (p_t[from][p_b] - p_t[to][p_b]);
		if (!edge_covers(ex, ey, p_t[from][p_a], p_t[from][p_b], p_cx, p_cy, p_extent)) {
			return false;
		}
	}
	return true;
}

// 26-separating conservative voxelization of a triangle in voxel units (VoxelizeTri26)
template <typename F>
void voxelize_triangle(const double p_t[3][3], F &&p_write) {
	const double e01[3] = { p_t[0][0] - p_t[1][0], p_t[0][1] - p_t[1][1], p_t[0][2] - p_t[1][2] };
	const double e20[3] = { p_t[2][0] - p_t[0][0], p_t[2][1] - p_t[0][1], p_t[2][2] - p_t[0][2] };
	const double n[3] = { e01[1] * e20[2] - e01[2] * e20[1], e01[2] * e20[0] - e01[0] * e20[2], e01[0] * e20[1] - e01[1] * e20[0] };
	const double w = -(n[0] * p_t[0][0] + n[1] * p_t[0][1] + n[2] * p_t[0][2]);
	int sz = 0;
	for (int a = 1; a < 3; ++a) {
		sz = std::fabs(n[a]) > std::fabs(n[sz]) ? a : sz;
	}
	if (std::fabs(n[sz]) < 1e-30) {
		return; // degenerate
	}
	const int sx = (1 << sz) & 3, sy = (1 << sx) & 3;
	const double depth[3] = { -n[sx] / n[sz], -n[sy] / n[sz], -w / n[sz] };
	const double extent = 0.5;
	const double extent_z = extent * (std::fabs(depth[0]) + std::fabs(depth[1]));
	double lo[3], hi[3];
	for (int a = 0; a < 3; ++a) {
		lo[a] = std::min({ p_t[0][a], p_t[1][a], p_t[2][a] });
		hi[a] = std::max({ p_t[0][a], p_t[1][a], p_t[2][a] });
	}
	const int min_x = int(std::lround(lo[sx] - extent)), max_x = int(std::lround(hi[sx] + extent));
	const int min_y = int(std::lround(lo[sy] - extent)), max_y = int(std::lround(hi[sy] + extent));
	const int min_z = int(std::lround(lo[sz] - extent)), max_z = int(std::lround(hi[sz] + extent));
	for (int y = min_y; y < max_y; ++y) {
		for (int x = min_x; x < max_x; ++x) {
			if (!covers(p_t, sx, sy, n[sz], x + 0.5, y + 0.5, extent)) {
				continue;
			}
			const double centre_z = depth[0] * (x + 0.5) + depth[1] * (y + 0.5) + depth[2];
			const int z0 = std::max(int(std::floor(centre_z - extent_z)), min_z);
			const int z1 = std::min(int(std::floor(centre_z + extent_z)), max_z - 1);
			for (int z = z0; z <= z1; ++z) {
				if (!covers(p_t, sy, sz, n[sx], y + 0.5, z + 0.5, extent) || !covers(p_t, sz, sx, n[sy], z + 0.5, x + 0.5, extent)) {
					continue;
				}
				VoxelKey k;
				k[sx] = x;
				k[sy] = y;
				k[sz] = z;
				p_write(k);
			}
		}
	}
}

using VoxelMap = std::unordered_map<VoxelKey, uint32_t, VoxelHash>;

void add_candidate(VoxelMap &r_map, std::vector<VoxelKey> &r_keys, const VoxelKey &p_k) {
	if (r_map.emplace(p_k, uint32_t(r_keys.size())).second) {
		r_keys.push_back(p_k);
	}
}

std::vector<VoxelKey> candidates(const VoxelSource &p_source, float p_size) {
	VoxelMap map;
	std::vector<VoxelKey> keys;
	const double inv = 1.0 / p_size;
	for (const std::array<float, 9> &tri : p_source.triangles) {
		const double t[3][3] = { { tri[0] * inv, tri[1] * inv, tri[2] * inv }, { tri[3] * inv, tri[4] * inv, tri[5] * inv },
			{ tri[6] * inv, tri[7] * inv, tri[8] * inv } };
		voxelize_triangle(t, [&](const VoxelKey &p_k) { add_candidate(map, keys, p_k); });
	}
	for (const std::array<float, 6> &box : p_source.boxes) {
		int lo[3], hi[3];
		for (int a = 0; a < 3; ++a) {
			lo[a] = int(std::floor((box[a] - box[3 + a]) * inv));
			hi[a] = int(std::floor((box[a] + box[3 + a]) * inv));
		}
		for (int z = lo[2]; z <= hi[2]; ++z) {
			for (int y = lo[1]; y <= hi[1]; ++y) {
				for (int x = lo[0]; x <= hi[0]; ++x) {
					add_candidate(map, keys, { x, y, z });
				}
			}
		}
	}
	return keys;
}

// ---- sampling the surface ----

struct Sampled {
	double coverage = 0.0;
	Sggx ndf;
	VertexAttributes surface; // where the last ray hit, overwritten per hit
};

Sampled sample_voxel(const VoxelKey &p_k, size_t p_index, float p_size, const RayScene &p_scene) {
	const std::vector<VoxelRay> &rays = voxel_rays();
	const size_t first = (p_index % RAY_VARIATIONS) * RAYS_PER_VOXEL;
	const double centre[3] = { (p_k[0] + 0.5) * p_size, (p_k[1] + 0.5) * p_size, (p_k[2] + 0.5) * p_size };
	Sampled s;
	uint32_t hits = 0;
	for (uint32_t r = 0; r < RAYS_PER_VOXEL; ++r) {
		const VoxelRay &vr = rays[first + r];
		Ray ray;
		for (int a = 0; a < 3; ++a) {
			ray.origin[a] = float(centre[a] + vr.origin[a] * p_size);
			ray.direction[a] = float(vr.direction[a]);
		}
		ray.t_min = 0.0f;
		ray.t_max = float(vr.length * p_size);
		Hit hit;
		if (!p_scene.intersect(ray, hit)) {
			continue;
		}
		float normal[3];
		p_scene.hit_normal(hit, normal);
		s.ndf.add(normal);
		s.surface = p_scene.hit_attributes(hit);
		++hits;
	}
	s.coverage = double(hits) / RAYS_PER_VOXEL;
	s.ndf.scale(1.0 / RAYS_PER_VOXEL);
	return s;
}

// Drop the least covered voxels while there are more than the total
// coverage, each handing its coverage and normals to its neighbours by how
// much of its surface faces them.
void thin(VoxelMap &r_map, std::vector<VoxelKey> &r_keys, std::vector<Sampled> &r_samples, std::vector<VoxelKey> &r_dropped) {
	double total = 0.0;
	std::set<std::pair<double, uint32_t>> heap;
	for (const VoxelKey &k : r_keys) {
		const uint32_t i = r_map.at(k);
		if (r_samples[i].coverage > 0.0) {
			heap.insert({ r_samples[i].coverage, i });
			total += r_samples[i].coverage;
			continue;
		}
		r_map.erase(k);
	}
	while (double(heap.size()) > total) {
		const auto [coverage, self] = *heap.begin();
		heap.erase(heap.begin());
		const VoxelKey k = r_keys[self];
		r_map.erase(k);
		r_dropped.push_back(k);
		struct Neighbour {
			uint32_t index;
			double weight;
		};
		std::vector<Neighbour> neighbours;
		double weights = 0.0;
		for (int z = -1; z <= 1; ++z) {
			for (int y = -1; y <= 1; ++y) {
				for (int x = -1; x <= 1; ++x) {
					const auto it = r_map.find({ k[0] + x, k[1] + y, k[2] + z });
					if (it == r_map.end()) {
						continue;
					}
					const double len = std::sqrt(double(x * x + y * y + z * z));
					const double dir[3] = { x / len, y / len, z / len };
					const double weight = r_samples[self].ndf.projected_area(dir);
					if (weight > 0.0) {
						neighbours.push_back({ it->second, weight });
						weights += weight;
					}
				}
			}
		}
		for (const Neighbour &n : neighbours) {
			Sampled &dst = r_samples[n.index];
			const double src_coverage = coverage * n.weight / weights;
			const double dst_coverage = dst.coverage;
			// the average of the source over and under the destination
			const double src_blend = (1.0 - 0.5 * dst_coverage) * n.weight / weights;
			const double dst_blend = 1.0 - 0.5 * src_coverage;
			dst.ndf = blend(r_samples[self].ndf, src_blend, dst.ndf, dst_blend);
			heap.erase({ dst_coverage, n.index });
			dst.coverage = src_coverage + dst_coverage - src_coverage * dst_coverage;
			heap.insert({ dst.coverage, n.index });
		}
	}
}

// a sampled voxel's fitted normals and the material inputs it hit
VoxelAttributes voxel_of(const Sampled &p_sample) {
	VoxelAttributes v = fit(p_sample.ndf);
	std::copy_n(p_sample.surface.uv, 2, v.uv);
	std::copy_n(p_sample.surface.uv2, 2, v.uv2);
	std::copy_n(p_sample.surface.color, 4, v.color);
	return v;
}

// ---- bricks (VoxelsToBricks) ----

void to_bricks(VoxelMap &r_map, const std::vector<VoxelKey> &p_keys, const std::vector<Sampled> &p_samples, VoxelResult &r_out) {
	std::set<VoxelKey> cells;
	for (const VoxelKey &k : p_keys) {
		if (r_map.count(k)) {
			cells.insert({ k[0] & ~3, k[1] & ~3, k[2] & ~3 });
		}
	}
	// (z, y, x) order
	std::vector<VoxelKey> sorted(cells.begin(), cells.end());
	std::sort(sorted.begin(), sorted.end(), [](const VoxelKey &p_a, const VoxelKey &p_b) {
		return std::tie(p_a[2], p_a[1], p_a[0]) < std::tie(p_b[2], p_b[1], p_b[0]);
	});
	for (const VoxelKey &cell : sorted) {
		VoxelKey start = { INT32_MAX, INT32_MAX, INT32_MAX };
		bool any = false;
		for (int i = 0; i < 64; ++i) {
			const VoxelKey v = { cell[0] + (i & 3), cell[1] + ((i >> 2) & 3), cell[2] + (i >> 4) };
			if (!r_map.count(v)) {
				continue;
			}
			for (int a = 0; a < 3; ++a) {
				start[a] = std::min(start[a], v[a]);
			}
			any = true;
		}
		if (!any) {
			continue; // taken by an earlier brick
		}
		Brick brick;
		std::copy(start.begin(), start.end(), brick.position);
		brick.first_voxel = uint32_t(r_out.voxels.size());
		for (int i = 0; i < 64; ++i) {
			const VoxelKey v = { start[0] + (i & 3), start[1] + ((i >> 2) & 3), start[2] + (i >> 4) };
			const auto it = r_map.find(v);
			if (it == r_map.end()) {
				continue;
			}
			brick.mask |= 1ull << i;
			r_out.voxels.push_back(voxel_of(p_samples[it->second]));
			r_map.erase(it);
		}
		r_out.bricks.push_back(brick);
	}
}

} // namespace

VoxelResult voxelize(const VoxelSource &p_source, float p_size, const RayScene &p_scene) {
	std::vector<VoxelKey> keys = candidates(p_source, p_size);
	VoxelMap map;
	for (uint32_t i = 0; i < keys.size(); ++i) {
		map.emplace(keys[i], i);
	}
	std::vector<Sampled> samples(keys.size());
	for (size_t i = 0; i < keys.size(); ++i) {
		samples[i] = sample_voxel(keys[i], i, p_size, p_scene);
	}
	VoxelResult out;
	thin(map, keys, samples, out.dropped);
	if (map.empty()) {
		// nothing hit: one voxel at the first child's first point, so the
		// group still has a coarser version
		const float *first = p_source.triangles.empty() ? p_source.boxes[0].data() : p_source.triangles[0].data();
		const VoxelKey k = { int32_t(std::floor(first[0] / p_size)), int32_t(std::floor(first[1] / p_size)), int32_t(std::floor(first[2] / p_size)) };
		keys = { k };
		map = { { k, 0u } };
		samples.assign(1, Sampled());
		const float up[3] = { 0.0f, 1.0f, 0.0f };
		samples[0].ndf.add(up);
	}
	to_bricks(map, keys, samples, out);
	return out;
}

void brick_voxel_boxes(const Brick *p_bricks, size_t p_count, float p_size, std::vector<std::array<float, 6>> &r_boxes) {
	for (size_t b = 0; b < p_count; ++b) {
		for (int i = 0; i < 64; ++i) {
			if (!(p_bricks[b].mask >> i & 1ull)) {
				continue;
			}
			const int v[3] = { p_bricks[b].position[0] + (i & 3), p_bricks[b].position[1] + ((i >> 2) & 3), p_bricks[b].position[2] + (i >> 4) };
			const float half = 0.5f * p_size;
			r_boxes.push_back({ (v[0] + 0.5f) * p_size, (v[1] + 0.5f) * p_size, (v[2] + 0.5f) * p_size, half, half, half });
		}
	}
}

} // namespace regolith::talus
