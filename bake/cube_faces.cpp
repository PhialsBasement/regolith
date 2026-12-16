// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "cube_faces.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

#include "parallel.hpp"

namespace regolith::bake {

namespace {

constexpr float WEIGHTS[3] = { 0.25f, 0.5f, 0.25f };

} // namespace

bool CubeFaces::open(const std::string &p_dir, int64_t p_m, int p_mip_count) {
	if (p_m < 2 || p_m > 65536 || p_mip_count < 1) {
		std::fprintf(stderr, "cube: m must be 2..65536\n");
		return false;
	}
	Mip top;
	top.m = p_m;
	const size_t per_face = size_t(p_m + 1) * size_t(p_m + 1);
	top.v.resize(per_face * FACE_COUNT);
	for (int face = 0; face < FACE_COUNT; ++face) {
		const std::string path = p_dir + "/face_" + std::to_string(face) + ".f32";
		std::ifstream in(path, std::ios::binary | std::ios::ate);
		if (!in || size_t(in.tellg()) != per_face * sizeof(float)) {
			std::fprintf(stderr, "cube: %s is missing or not %zu samples\n", path.c_str(), per_face);
			return false;
		}
		in.seekg(0);
		in.read(reinterpret_cast<char *>(top.v.data() + per_face * face), std::streamsize(per_face * sizeof(float)));
		if (!in) {
			return false;
		}
	}
	for (float h : top.v) {
		if (!std::isfinite(h)) {
			std::fprintf(stderr, "cube: a sample is not finite\n");
			return false;
		}
	}
	mips_.clear();
	mips_.push_back(std::move(top));
	while (int(mips_.size()) < p_mip_count) {
		if (mips_.back().m % 2 != 0) {
			std::fprintf(stderr, "cube: m %lld does not halve %d times\n", (long long)p_m, p_mip_count - 1);
			return false;
		}
		build_mip();
	}
	return true;
}

float CubeFaces::filtered(const Mip &p_fine, int p_face, int64_t p_gi, int64_t p_gj) const {
	float sum = 0.0f;
	for (int b = -1; b <= 1; ++b) {
		for (int a = -1; a <= 1; ++a) {
			const FaceSample s = canonical_sample(fold_lattice(p_face, p_gi + a, p_gj + b, p_fine.m), p_fine.m);
			sum += WEIGHTS[a + 1] * WEIGHTS[b + 1] * p_fine.v[index(p_fine, s)];
		}
	}
	return sum;
}

void CubeFaces::build_mip() {
	const Mip &fine = mips_.back();
	Mip coarse;
	coarse.m = fine.m / 2;
	const int64_t side = coarse.m + 1;
	coarse.v.resize(size_t(side * side) * FACE_COUNT);
	parallel_for(size_t(FACE_COUNT * side), [&](size_t p_row) {
		const int face = int(p_row / size_t(side));
		const int64_t gj = int64_t(p_row % size_t(side));
		for (int64_t gi = 0; gi < side; ++gi) {
			coarse.v[size_t((face * side + gj) * side + gi)] = filtered(fine, face, 2 * gi, 2 * gj);
		}
	});
	mips_.push_back(std::move(coarse));
}

float CubeFaces::value(int p_mip, const FaceSample &p_canonical) const {
	return mips_[size_t(p_mip)].v[index(mips_[size_t(p_mip)], p_canonical)];
}

double CubeFacesSampler::rho(int p_level, const FaceSample &p_canonical, int64_t, const IVec3 &) const {
	const int mip = data_level_ - p_level;
	if (mip < 0 || mip >= faces_.mip_count()) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	return faces_.value(mip, p_canonical);
}

} // namespace regolith::bake
