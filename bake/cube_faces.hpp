// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "regolith/cube.hpp"
#include "tile_bake.hpp"

namespace regolith::bake {

// Heights already on the cube lattice: six face files face_<0..5>.f32 of
// (m+1)^2 little-endian float32 metres over the datum, gj rows of gi,
// in docs/rgp1.md's face layout. Each mip halves m; a coarse sample is
// the [1 2 1]/4 filter of the finer samples around it, read across face
// edges by the lattice's fold, so every level is made from the finest.
class CubeFaces {
public:
	bool open(const std::string &p_dir, int64_t p_m, int p_mip_count);
	int mip_count() const { return int(mips_.size()); }
	// The canonical sample's value at mip p_mip (m halved p_mip times).
	float value(int p_mip, const FaceSample &p_canonical) const;

private:
	struct Mip {
		int64_t m = 0;
		std::vector<float> v; // 6 faces of (m+1)^2
	};
	size_t index(const Mip &p_mip, const FaceSample &p_sample) const {
		const int64_t side = p_mip.m + 1;
		return size_t((p_sample.face * side + p_sample.gj) * side + p_sample.gi);
	}
	float filtered(const Mip &p_fine, int p_face, int64_t p_gi, int64_t p_gj) const;
	void build_mip();

	std::vector<Mip> mips_;
};

// Height pack from CubeFaces: the faces' m is the lattice of
// p_data_level; level L reads mip (p_data_level - L).
class CubeFacesSampler : public LevelSampler {
public:
	CubeFacesSampler(const CubeFaces &p_faces, int p_data_level) :
			faces_(p_faces), data_level_(p_data_level) {}
	double rho(int p_level, const FaceSample &p_canonical, int64_t p_m, const IVec3 &p_point) const override;

private:
	const CubeFaces &faces_;
	int data_level_;
};

} // namespace regolith::bake
